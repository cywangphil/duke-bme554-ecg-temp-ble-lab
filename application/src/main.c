#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h> 
#include <zephyr/logging/log.h>  // needs CONFIG_LOG=y in your prj.conf
#include <zephyr/drivers/adc.h> // CONFIG_ADC=y
#include <zephyr/drivers/pwm.h> // CONFIG_PWM=y
#include <zephyr/smf.h> // CONFIG_SMF=y
#include <zephyr/drivers/sensor.h>  // prf.conf -> CONFIG_SENSOR=y

#include "ble-lib.h"
#include "calc_cycles.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

// define macros 
#define RETURN_TO_IDLE_BUTTON_PRESS_EVENT BIT(0)
#define TEMP_MEASURE_BUTTON_PRESS_EVENT BIT(1)
#define ECG_BUTTON_PRESS_EVENT BIT(2)
#define RESET_BUTTON_PRESS_EVENT BIT(3)

K_EVENT_DEFINE(adc_completion_events);
#define ARRAY_DONE_EVENT BIT(4)

// Differential ADC parameters
#define DIFF_ADC_CYCLE 20
#define DIFF_ADC_FREQ 10
#define BUFFER_ARRAY_LEN (DIFF_ADC_CYCLE * DIFF_ADC_FREQ*2)
int16_t buf;
int16_t diff_buf[BUFFER_ARRAY_LEN];  // define buffer array to hold ADC samples

#define ARRAY_LEN_TIMER 1000 // # of samples * ADC timer each 5 msec = # of total secs
#define ADC_TIMER_INTERVAL_MS 5

int16_t buff_array[ARRAY_LEN_TIMER];
int arr_idx = 0;
struct adc_sequence diff_sequence = {
        .buffer = &buf,  // buf is now a pointer to the first index of an array
        .buffer_size = sizeof(buf),  // need to specify the size of the buffer array in bytes
};

// Temp Sensor parameters
int read_temperature_sensor(const struct device *temp_sensor, float *temperature_degC);
const struct device *const temp_sensor = DEVICE_DT_GET_ONE(jedec_jc_42_4_temp);
float temperature_degC;

int in_ecg_mode = 0; // flag to indicate if in ECG mode
int ecg_blink_on_time_ms;
int ecg_blink_off_time_ms;

// For BLE
int32_t temperature_degC_ble = 0;
struct k_event errors;
uint8_t heart_rate_bpm = 0;
int32_t battery_voltage_mV = 0;

// define structs based on DT aliases
static const struct pwm_dt_spec pwm1 = PWM_DT_SPEC_GET(DT_ALIAS(pwm1)); // pointer (?)
static const struct pwm_dt_spec pwm2 = PWM_DT_SPEC_GET(DT_ALIAS(pwm2));

/* Define some macros to use some Zephyr macros to help read the DT
configuration based on the ADC channel alias */
#define ADC_DT_SPEC_GET_BY_ALIAS(adc_alias)                    \
{                                                            \
    .dev = DEVICE_DT_GET(DT_PARENT(DT_ALIAS(adc_alias))),      \
    .channel_id = DT_REG_ADDR(DT_ALIAS(adc_alias)),            \
    ADC_CHANNEL_CFG_FROM_DT_NODE(DT_ALIAS(adc_alias))          \
}

/* Intialize the ADC struct to store all the DT parameters */
static const struct adc_dt_spec adc_vadc = ADC_DT_SPEC_GET_BY_ALIAS(vadc);
static const struct adc_dt_spec adc_vdiff = ADC_DT_SPEC_GET_BY_ALIAS(vadc1);
// define globals and DT-based hardware structs

const struct gpio_dt_spec return_to_idle_button = GPIO_DT_SPEC_GET(DT_ALIAS(returntoidlebutton), gpios);
const struct gpio_dt_spec reset_button = GPIO_DT_SPEC_GET(DT_ALIAS(resetbutton), gpios);
const struct gpio_dt_spec temp_measure_button = GPIO_DT_SPEC_GET(DT_ALIAS(tempmeasurebutton), gpios);
const struct gpio_dt_spec ecg_button = GPIO_DT_SPEC_GET(DT_ALIAS(ecgbutton), gpios);

const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
const struct gpio_dt_spec ivpump_led = GPIO_DT_SPEC_GET(DT_ALIAS(ivpump), gpios);
const struct gpio_dt_spec buzzer_led = GPIO_DT_SPEC_GET(DT_ALIAS(buzzer), gpios);
const struct gpio_dt_spec error_led = GPIO_DT_SPEC_GET(DT_ALIAS(error), gpios);

// define callback functions
void return_to_idle_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void temp_measure_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void ecg_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

// initialize GPIO Callback Structs
static struct gpio_callback return_to_idle_button_cb;  // example; need one per callback (button)  
static struct gpio_callback reset_button_cb;  // example; need one per callback (button)
static struct gpio_callback temp_measure_button_cb;  // example; need one per callback (button)  
static struct gpio_callback ecg_button_cb;  // example; need one per callback (button)

void timer_adc_handler(struct k_timer *timer_adc_timer);
void error_blink_timer_handler(struct k_timer *timer);
void one_min_timer_handler(struct k_timer *one_min_timer);
void ecg_blink_on_timer_handler(struct k_timer *ecg_blink_on_timer);
void ecg_blink_off_timer_handler(struct k_timer *ecg_blink_off_timer);

K_TIMER_DEFINE(timer_adc_timer, timer_adc_handler, NULL);
K_TIMER_DEFINE(one_min_timer, one_min_timer_handler, NULL);

K_TIMER_DEFINE(error_blink_timer, error_blink_timer_handler, NULL);
K_TIMER_DEFINE(ecg_blink_on_timer, ecg_blink_on_timer_handler, NULL);
K_TIMER_DEFINE(ecg_blink_off_timer, ecg_blink_off_timer_handler, NULL);

void heartbeat_thread(void *, void *, void *); // defining thread_fn for heartbeat_thread
K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

// define kernel events
K_EVENT_DEFINE(button_events);

/* Forward declaration of state table */
static const struct smf_state states[];

/* List of states */
enum state {INIT, IDLE, TEMPMEASURE, ECG, ERROR};



/* User defined object */
struct s_object {
        /* This must be first */
        struct smf_ctx ctx;

        /* Other state specific data add here */
} s_obj;

static struct k_poll_signal async_adc_signal;
static struct k_poll_event async_adc_event = K_POLL_EVENT_INITIALIZER(
    K_POLL_TYPE_SIGNAL,
    K_POLL_MODE_NOTIFY_ONLY,
    &async_adc_signal
);
// static int callback_count = 0; 

static enum adc_action async_adc_callback(const struct device *dev,
                                          const struct adc_sequence *sequence,
                                          uint16_t sampling_index)
{
    // callback_count++;

    // if (callback_count % 50 == 0) {
    //     LOG_DBG("Async ADC callback: sample %d", sampling_index);
    // }

    if (sampling_index < BUFFER_ARRAY_LEN - 1) {
        return ADC_ACTION_CONTINUE;
    } else {
        // LOG_INF("Async ADC sequence complete, %d samples collected", BUFFER_ARRAY_LEN);
        return ADC_ACTION_FINISH;
    }
}

static void init_run(void *o)
{
    int err;
    // check that the PWM controller is ready
    if (!device_is_ready(pwm1.dev))  {
    LOG_ERR("PWM device %s is not ready.", pwm1.dev->name);
    smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    return; // -1;
    }

    if (!device_is_ready(pwm2.dev))  {
    LOG_ERR("PWM device %s is not ready.", pwm2.dev->name);
    smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    return; // -1;
    }

    /* Check that the ADC interface is ready */
    if (!device_is_ready(adc_vadc.dev)) {
        LOG_ERR("ADC controller device(s) not ready");
        return; // -1;
    }

    /* Configure the ADC channel */
    err = adc_channel_setup_dt(&adc_vadc);
    if (err < 0) {
        LOG_ERR("Could not setup ADC channel (%d)", err);
        return; // err;
    }

    /* Check that the ADC interface is ready */
    if (!device_is_ready(adc_vdiff.dev)) {
        LOG_ERR("ADC controller device(s) not ready");
        return; // -1;
    }

    /* Configure the ADC channel */
    err = adc_channel_setup_dt(&adc_vdiff);
    if (err < 0) {
        LOG_ERR("Could not setup ADC channel (%d)", err);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }

    // int ret;
    // check if interface is ready, checking one GPIO might be sufficient
    if (!device_is_ready(return_to_idle_button.port)) {
        LOG_ERR("gpio0 interface not ready.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; //-1;  // exit code that will exit main()
    }

    // configure GPIO pin
    err = gpio_pin_configure_dt(&return_to_idle_button, GPIO_INPUT);
    if (err < 0) {
        LOG_ERR("Cannot configure ADC read button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }
    err = gpio_pin_configure_dt(&reset_button, GPIO_INPUT);
    if (err < 0) {
        LOG_ERR("Cannot configure reset button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }
    err = gpio_pin_configure_dt(&temp_measure_button, GPIO_INPUT);
    if (err < 0) {
        LOG_ERR("Cannot configure diff ADC button.");
        return; // err;
    }
    err = gpio_pin_configure_dt(&ecg_button, GPIO_INPUT);
    if (err < 0) {
        LOG_ERR("Cannot configure freq down button.");
        return; // err;
    }

    err = gpio_pin_configure_dt(&heartbeat_led, GPIO_OUTPUT_ACTIVE);
    if (err < 0) {
        LOG_ERR("Cannot configure heartbeat LED.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }
    err = gpio_pin_configure_dt(&ivpump_led, GPIO_OUTPUT_INACTIVE);
    if (err < 0) {
        LOG_ERR("Cannot configure ivpump LED.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }
    err = gpio_pin_configure_dt(&buzzer_led, GPIO_OUTPUT_INACTIVE);
    if (err < 0) {
        LOG_ERR("Cannot configure buzzer LED.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // err;
    }
    err = gpio_pin_configure_dt(&error_led, GPIO_OUTPUT_INACTIVE);
    if (err < 0) {
        LOG_ERR("Cannot configure error LED.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return;// err;
    }

    // associate callback with GPIO pin
    // trigger on transition from INACTIVE -> ACTIVE; ACTIVE could be HIGH or LOW
    err = gpio_pin_interrupt_configure_dt(&return_to_idle_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to sw0/sleep button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    }
    err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to sw3/reset button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    }
    err = gpio_pin_interrupt_configure_dt(&temp_measure_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to diff ADC button.");
    }
    err = gpio_pin_interrupt_configure_dt(&ecg_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to freq down button.");
    }
    // populate CB struct with information about the CB function and pin
    // Reset button could be in init
    // whenever we need to reenable a button after disableing (when we reenter blink state)
    gpio_init_callback(&return_to_idle_button_cb, return_to_idle_button_callback, BIT(return_to_idle_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&return_to_idle_button, &return_to_idle_button_cb);

    gpio_init_callback(&reset_button_cb, reset_button_callback, BIT(reset_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&reset_button, &reset_button_cb);

    gpio_init_callback(&temp_measure_button_cb, temp_measure_button_callback, BIT(temp_measure_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&temp_measure_button, &temp_measure_button_cb);

    gpio_init_callback(&ecg_button_cb, ecg_button_callback, BIT(ecg_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&ecg_button, &ecg_button_cb);

    // check that the temperature sensor is ready
    if (!device_is_ready(temp_sensor)) {
        LOG_ERR("Temperature sensor %s is not ready", temp_sensor->name);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; // -1;
    }
    else {
        LOG_INF("Temperature sensor %s is ready", temp_sensor->name);
    }

    err = bluetooth_init(&bluetooth_callbacks, &remote_service_callbacks);
    if (err) {
        LOG_ERR("Bluetooth initialization failed (err %d)", err);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return;
    }
    LOG_INF("Bluetooth initialized successfully");

    smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);              
}

static void idle_entry(void *o)
{

}

static void idle_run(void *o)
{
    k_timer_start(&one_min_timer, K_NO_WAIT, K_SECONDS(60));
    // stay in idle until ADC read button is pressed
    uint32_t events = k_event_wait(&button_events, RETURN_TO_IDLE_BUTTON_PRESS_EVENT | RESET_BUTTON_PRESS_EVENT | TEMP_MEASURE_BUTTON_PRESS_EVENT | ECG_BUTTON_PRESS_EVENT, true, K_FOREVER);
 
    // if (events & RETURN_TO_IDLE_BUTTON_PRESS_EVENT) {
    //     LOG_INF("ADC read button event detected in IDLE state.");  // logging module output
    //     smf_set_state(SMF_CTX(&s_obj), &states[]);
    // }

    if (events & TEMP_MEASURE_BUTTON_PRESS_EVENT) {
        LOG_INF("Temp measure button event detected in IDLE state.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[TEMPMEASURE]);
    }

    if (events & ECG_BUTTON_PRESS_EVENT) {
        LOG_INF("ECG button event detected in IDLE state.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[ECG]);
    }

    if (events & RESET_BUTTON_PRESS_EVENT) {
        LOG_INF("Reset button event detected in IDLE state.");  // logging module output
        temperature_degC = 0;
        temperature_degC_ble = 0;
        heart_rate_bpm = 0;
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
    }
}

static void idle_exit(void *o)
{
    k_timer_stop(&one_min_timer);
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
}

static void temp_measure_run(void *o)
{
    int ret;
        // read temperature sensor
    ret = read_temperature_sensor(temp_sensor, &temperature_degC);
        if (ret != 0) {
            LOG_ERR("There was a problem reading the temperature sensor (%d)", ret);
            smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
            return ret;
        }
        temperature_degC = temperature_degC + 0.5; // rounding up
        temperature_degC_ble = (int32_t)temperature_degC;
        // make sure CONFIG_CBPRINTF_FP_SUPPORT=y is set in `prf.conf` for float support
        LOG_INF("Temperature: %f", (double)temperature_degC);
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);

    // // Send BLE notification for temperature
    if (current_conn) {
        int err = bt_gatt_notify(current_conn, attr_temp, 
                                &temperature_degC_ble, sizeof(temperature_degC_ble));
        if (err) {
            LOG_ERR("Failed to send temperature notification (err %d)", err);
        } else {
            LOG_INF("Temperature notification sent: %d °C", temperature_degC_ble);
        }
    }

    uint32_t events = k_event_wait(&button_events, RETURN_TO_IDLE_BUTTON_PRESS_EVENT | RESET_BUTTON_PRESS_EVENT | TEMP_MEASURE_BUTTON_PRESS_EVENT | ECG_BUTTON_PRESS_EVENT, true, K_NO_WAIT);
 
    if (events & RETURN_TO_IDLE_BUTTON_PRESS_EVENT) {
        LOG_INF("Return to IDLE button event detected in TEMP Measurment state.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
    }

    if (events & RESET_BUTTON_PRESS_EVENT) {
        LOG_INF("Reset button event detected in TEMP Measurment state.");  // logging module output
        temperature_degC = 0;
        temperature_degC_ble = 0;
        heart_rate_bpm = 0;
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
    }
}

static void ecg_entry(void *o)
{
    in_ecg_mode = 1;
    (void)adc_sequence_init_dt(&adc_vdiff, &diff_sequence);
    arr_idx = 0;
    k_event_clear(&button_events, ECG_BUTTON_PRESS_EVENT);
}

static void ecg_run(void *o)
{
    // start ADC timer for ECG data collection: update each 5 sec 
    while (in_ecg_mode) {
        LOG_INF("Starting ECG data collection...");
        k_timer_start(&timer_adc_timer, K_MSEC(ADC_TIMER_INTERVAL_MS), K_MSEC(ADC_TIMER_INTERVAL_MS));
        uint32_t DIFF_ADC_EVENTS = k_event_wait(&adc_completion_events, ARRAY_DONE_EVENT, true, K_FOREVER);
        if (DIFF_ADC_EVENTS & ARRAY_DONE_EVENT) {
            LOG_INF("ECG data collection complete.");

            // Calculate heart rate
            heart_rate_bpm = calc_heart_rate(buff_array, ARRAY_LEN_TIMER, ARRAY_LEN_TIMER/ADC_TIMER_INTERVAL_MS);
            // heart_rate_bpm = 60; // for testing
            // LOG_INF("Heart Rate: %d BPM", heart_rate_bpm); // for testing
            if (heart_rate_bpm > 0) {
                LOG_INF("Heart Rate: %d BPM", heart_rate_bpm);
            } else {
                LOG_WRN("Could not detect heartbeat");
                // heart_rate_bpm = 60; // for testing
            }

            if (current_conn) {
                int err = bt_hrs_notify(heart_rate_bpm);
                if (err) {
                    LOG_ERR("Failed to send heart rate notification (err %d)", err);
                } else {
                    LOG_INF("Heart rate notification sent: %d BPM", heart_rate_bpm);
                }
            }

            int blink_interval_ms = 60000 / heart_rate_bpm;
            ecg_blink_on_time_ms = blink_interval_ms / 4; // LED on for 25% of the interval
            ecg_blink_off_time_ms = blink_interval_ms - ecg_blink_on_time_ms;

            arr_idx = 0; // reset array index for next ECG data collection

            gpio_pin_set_dt(&buzzer_led, 1);
            k_timer_start(&ecg_blink_on_timer, K_MSEC(ecg_blink_on_time_ms), K_NO_WAIT);
            // LOG_HEXDUMP_INF(buff_array, sizeof(buff_array), "ECG data:");
            k_timer_stop(&timer_adc_timer);
            // smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
        }

        // Exit ECG mode on button press
        uint32_t events = k_event_wait(&button_events, RETURN_TO_IDLE_BUTTON_PRESS_EVENT | TEMP_MEASURE_BUTTON_PRESS_EVENT | ECG_BUTTON_PRESS_EVENT | RESET_BUTTON_PRESS_EVENT, false, K_NO_WAIT);

        if (events & RETURN_TO_IDLE_BUTTON_PRESS_EVENT) {
            LOG_INF("Return to idle button event detected in ECG state.");  // logging module output
            k_timer_stop(&timer_adc_timer);
            in_ecg_mode = 0;
            smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
            k_event_clear(&button_events, RETURN_TO_IDLE_BUTTON_PRESS_EVENT);
        }

        if (events & TEMP_MEASURE_BUTTON_PRESS_EVENT) {
            LOG_INF("Temp measure button event detected in ECG state.");  // logging module output
            int ret;
            // read temperature sensor
            ret = read_temperature_sensor(temp_sensor, &temperature_degC);
                if (ret != 0) {
                    LOG_ERR("There was a problem reading the temperature sensor (%d)", ret);
                    smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
                    return ret;
                }
            temperature_degC = temperature_degC + 0.5; // rounding up
            temperature_degC_ble = (int32_t)temperature_degC;
            k_event_clear(&button_events, TEMP_MEASURE_BUTTON_PRESS_EVENT);
            // make sure CONFIG_CBPRINTF_FP_SUPPORT=y is set in `prf.conf` for float support
            LOG_INF("Temperature: %f", (double)temperature_degC);
            // smf_set_state(SMF_CTX(&s_obj), &states[ECG]);
            // // Send BLE notification for temperature
            if (current_conn) {
                int err = bt_gatt_notify(current_conn, attr_temp, 
                                        &temperature_degC_ble, sizeof(temperature_degC_ble));
                if (err) {
                    LOG_ERR("Failed to send temperature notification (err %d)", err);
                } else {
                    LOG_INF("Temperature notification sent: %d°C", temperature_degC_ble);
                }
            }
        }

        if (events & ECG_BUTTON_PRESS_EVENT) {
            LOG_INF("ECG button event detected in ECG state.");  // logging module output
            k_timer_stop(&timer_adc_timer);
            in_ecg_mode = 0;
            smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
        }

        if (events & RESET_BUTTON_PRESS_EVENT) {
            LOG_INF("Reset button event detected in ECG state.");  // logging module output
            k_timer_stop(&timer_adc_timer);
            in_ecg_mode = 0;
            temperature_degC = 0;
            temperature_degC_ble = 0;
            heart_rate_bpm = 0;
            smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
        }
    }
}

static void error_entry(void *o)
{
    pwm_set_pulse_dt(&pwm1, 0U);
    k_thread_suspend(heartbeat_thread_id);
    LOG_ERR("Entering error state!");  // logging module output

    // Set an error code (you can define different error codes)
    k_event_post(&errors, BIT(0)); // Generic error flag
    
    // Send BLE notification for error
    if (current_conn) {
        uint32_t error_code = errors.events;
        int err = bt_gatt_notify(current_conn, attr_error, 
                                &error_code, sizeof(error_code));
        if (err) {
            LOG_ERR("Failed to send error notification (err %d)", err);
        } else {
            LOG_INF("Error notification sent: 0x%08x", error_code);
        }
    }

    gpio_pin_set_dt(&ivpump_led, 1);  // turn on ivpump LED
    gpio_pin_set_dt(&buzzer_led, 1);  // turn on buz
    gpio_pin_set_dt(&error_led, 1);  // turn on error LED
    gpio_pin_set_dt(&heartbeat_led, 1);  // turn on heartbeat LED
}

static void error_run(void *o)
{
    k_timer_start(&error_blink_timer, K_MSEC(250), K_MSEC(250));
    uint32_t events = k_event_wait(&button_events, RESET_BUTTON_PRESS_EVENT , true, K_FOREVER);
 
    if (events & RESET_BUTTON_PRESS_EVENT) {
        LOG_INF("Reset button pressed in ERROR state.");  // logging module output
        temperature_degC = 0;
        temperature_degC_ble = 0;
        heart_rate_bpm = 0;
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
    }
}

static void error_exit(void *o)
{
    k_timer_stop(&error_blink_timer);
    gpio_pin_set_dt(&error_led, 0);  // turn off error LED
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
    gpio_pin_set_dt(&buzzer_led, 0);  // turn off bug    
    gpio_pin_set_dt(&heartbeat_led, 0);  // turn off heartbeat LED
    k_thread_resume(heartbeat_thread_id);
}

static const struct smf_state states[] = {
        [INIT] = SMF_CREATE_STATE(NULL, init_run, NULL, NULL, NULL),
        [IDLE] = SMF_CREATE_STATE(idle_entry, idle_run, idle_exit, NULL, NULL),
        [TEMPMEASURE] = SMF_CREATE_STATE(NULL, temp_measure_run, NULL, NULL, NULL),
        [ECG] = SMF_CREATE_STATE(ecg_entry, ecg_run, NULL, NULL, NULL),
        [ERROR] = SMF_CREATE_STATE(error_entry, error_run, error_exit, NULL, NULL),
};

int main(void)
{
    /* below are some functional examples to get you started, but this is 
       just a starting point, not a complete program! */
    smf_set_initial(SMF_CTX(&s_obj), &states[INIT]);
    while (1) {
        // run the state machine in this indefinite loop

        int ret;
        ret = smf_run_state(SMF_CTX(&s_obj));
        if (ret) {
            /* handle return code and terminate state machine */
            smf_set_terminate(SMF_CTX(&s_obj), ret);
            break;
        }

        k_msleep(10);  // include a very short sleep statement to allow any LOG messages to be printed
    }
}

// define callback functions
void return_to_idle_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, RETURN_TO_IDLE_BUTTON_PRESS_EVENT);
    // smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
    LOG_INF("Return to IDLE button pressed.");  // logging module output 
}

void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, RESET_BUTTON_PRESS_EVENT); 
}

void temp_measure_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, TEMP_MEASURE_BUTTON_PRESS_EVENT);
    LOG_INF("Temp Measure button pressed.");  // logging module output 
}

void ecg_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, ECG_BUTTON_PRESS_EVENT);
    LOG_INF("ECG button pressed.");  // logging module output 
}

void timer_adc_handler(struct k_timer *timer)
{
    int ret = adc_read(adc_vdiff.dev, &diff_sequence);
    if (arr_idx < ARRAY_LEN_TIMER){
        buff_array[arr_idx] = buf;
        arr_idx++;
        int32_t val_mv = buf;  // val_mv is now the raw ADC value
        adc_raw_to_millivolts_dt(&adc_vdiff, &val_mv);  
    }else{
        k_event_post(&adc_completion_events, ARRAY_DONE_EVENT);
    }
}

void one_min_timer_handler(struct k_timer *one_min_timer)
{
    struct adc_sequence sequence = {
        .buffer = &buf,
        .buffer_size = sizeof(buf), // bytes
    };
    LOG_INF("Measuring %s (channel %d)... ", adc_vadc.dev->name, adc_vadc.channel_id);
    
    (void)adc_sequence_init_dt(&adc_vadc, &sequence);

    int ret;
    ret = adc_read(adc_vadc.dev, &sequence);

    int32_t val_mv;  //note that adc_raw_to_millivolts_dt() takes a int32_t* to modify the value in place
    val_mv = buf;  // val_mv is now the raw ADC value
    ret = adc_raw_to_millivolts_dt(&adc_vadc, &val_mv); // remember that the vadc struct containts all the DT parameters
    // val_mv now contains the ADC value in millivolts
    // add in some error checking
    if (ret < 0) {
        LOG_ERR("Buffer cannot be converted to mV; returning raw buffer value.");
    } else {
        LOG_INF("ADC Value (mV): %d", val_mv);
    }

    // Update battery level via BLE
    battery_voltage_mV = val_mv;
    bluetooth_set_battery_level(battery_voltage_mV);

    if (val_mv < 0) val_mv = 0;
    if (val_mv > 3000) val_mv = 3000;
    uint32_t pulse_ns = ((uint64_t)val_mv * pwm1.period) / 3000;
    uint32_t duty_percent = (val_mv * 100) / 3000;

    LOG_INF("Setting PWM: %d mV -> %u%% duty cycle (%u ns)", val_mv, duty_percent, pulse_ns);

    ret = pwm_set_pulse_dt(&pwm1, pulse_ns);
    if (ret) {
        LOG_ERR("Could not set pwm1 driver.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    }
}

void error_blink_timer_handler(struct k_timer *timer)
{
    gpio_pin_toggle_dt(&error_led);
    gpio_pin_toggle_dt(&buzzer_led);
    gpio_pin_toggle_dt(&ivpump_led);
    gpio_pin_toggle_dt(&heartbeat_led);
}

void ecg_blink_on_timer_handler(struct k_timer *timer)
{
    gpio_pin_toggle_dt(&buzzer_led);
    k_timer_start(&ecg_blink_off_timer, K_MSEC(ecg_blink_off_time_ms), K_NO_WAIT);
}

void ecg_blink_off_timer_handler(struct k_timer *timer)
{
    gpio_pin_toggle_dt(&buzzer_led);
    k_timer_start(&ecg_blink_on_timer, K_MSEC(ecg_blink_on_time_ms), K_NO_WAIT);
}

int read_temperature_sensor(const struct device *temp_sensor, float *temperature_degC) {
    /*  Fetch-n-get temperature sensor data
        INPUTS:
            temp_sensor (const struct device *) - temperature sensor device
            temperature_degC (float *) - pointer to store temperature in degrees Celsius
        RETURNS:
            0 - success
            Otherwise, error code
    */
    struct sensor_value sensor_vals = {.val1 = 0, .val2 = 0};
    int err = sensor_sample_fetch(temp_sensor);
    if (err != 0) {
        LOG_ERR("Temperature sensor fetch(): %d", err);
        return err;
    }
    else {
        // sensor channels: https://docs.zephyrproject.org/latest/doxygen/html/group__sensor__interface.html#gaaa1b502bc029b10d7b23b0a25ef4e934

        err = sensor_channel_get(temp_sensor, SENSOR_CHAN_AMBIENT_TEMP, &sensor_vals);
        if (err != 0) {
            LOG_ERR("Temperature sensor get(): %d", err);
            return err;
        }
    }
        
        // data returned in kPa
        *temperature_degC = sensor_value_to_float(&sensor_vals);
        LOG_INF("Temperature (deg C): %f", (double)*temperature_degC);
        return 0;
}

void heartbeat_thread(void *, void *, void *) // defining thread_fn for heartbeat_thread
{
    while (1) {
        gpio_pin_set_dt(&heartbeat_led, 1);  // ON
        // LOG_INF("Heartbeat LED ON.");  // logging module output
        k_msleep(500);
        gpio_pin_set_dt(&heartbeat_led, 0);  // OFF
        // LOG_INF("Heartbeat LED OFF.");  // logging module output
        k_msleep(500);
        // do something periodically
    }
}