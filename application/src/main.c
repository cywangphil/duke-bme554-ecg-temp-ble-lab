#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h> 
#include <zephyr/logging/log.h>  // needs CONFIG_LOG=y in your prj.conf
#include <zephyr/drivers/adc.h> // CONFIG_ADC=y
#include <zephyr/drivers/pwm.h> // CONFIG_PWM=y
#include <zephyr/smf.h> // CONFIG_SMF=y

#include "calc_cycles.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

// define macros 
#define HEARTBEAT_TOGGLE_INTERVAL_MS 500 // 1 Hz blink rate
#define FREQ_UPPER_LIMIT_HZ 5
#define FREQ_LOWER_LIMIT_HZ 1
#define LED_BLINK_FREQ_HZ 2 // 2 Hz = 250 ms interval --> 500/FREQ
#define FREQ_UP_INC_HZ 1
#define FREQ_DOWN_INC_HZ 1
#define BLINK_TIME_SINGLE_SAMPLE_MS 5000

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

// Differential ADC parameters
#define DIFF_ADC_CYCLE 20
#define DIFF_ADC_FREQ 10
#define BUFFER_ARRAY_LEN (DIFF_ADC_CYCLE * DIFF_ADC_FREQ*2)
int16_t buf;
int16_t diff_buf[BUFFER_ARRAY_LEN];  // define buffer array to hold ADC samples

/* Intialize the ADC struct to store all the DT parameters */
static const struct adc_dt_spec adc_vadc = ADC_DT_SPEC_GET_BY_ALIAS(vadc);
static const struct adc_dt_spec adc_vdiff = ADC_DT_SPEC_GET_BY_ALIAS(vadc1);
// define globals and DT-based hardware structs

const struct gpio_dt_spec ADC_measure_button = GPIO_DT_SPEC_GET(DT_ALIAS(adcmeasurebutton), gpios);
const struct gpio_dt_spec reset_button = GPIO_DT_SPEC_GET(DT_ALIAS(resetbutton), gpios);
const struct gpio_dt_spec diff_ADC_button = GPIO_DT_SPEC_GET(DT_ALIAS(diffadcbutton), gpios);
// const struct gpio_dt_spec freq_down_button = GPIO_DT_SPEC_GET(DT_ALIAS(freqdownbutton), gpios);

const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
const struct gpio_dt_spec ivpump_led = GPIO_DT_SPEC_GET(DT_ALIAS(ivpump), gpios);
const struct gpio_dt_spec buzzer_led = GPIO_DT_SPEC_GET(DT_ALIAS(buzzer), gpios);
const struct gpio_dt_spec error_led = GPIO_DT_SPEC_GET(DT_ALIAS(error), gpios);

// define callback functions
void ADC_measure_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void diff_ADC_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
// void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

// initialize GPIO Callback Structs
static struct gpio_callback ADC_measure_button_cb;  // example; need one per callback (button)  
static struct gpio_callback reset_button_cb;  // example; need one per callback (button)
static struct gpio_callback diff_ADC_button_cb;  // example; need one per callback (button)  
// static struct gpio_callback freq_down_button_cb;  // example; need one per callback (button)

// define timers
// void heartbeat_timer_handler(struct k_timer *heartbeat_timer);
// void heartbeat_timer_stop(struct k_timer *heartbeat_timer);
// void heartbeat_timer_work_handler(struct k_work *timer_work);
// void blink_timer_handler(struct k_timer *blink_timer);
// void blink_timer_stop(struct k_timer *blink_timer);

void five_S_timer_handler(struct k_timer *five_S_timer);
void single_sample_ten_timer_handler(struct k_timer *timer_work);
void single_sample_ninety_timer_handler(struct k_timer *timer_work);
void timer_adc_handler(struct k_timer *timer_adc_timer);
// void blink_timer_work_handler(struct k_work *timer_work);

// K_TIMER_DEFINE(heartbeat_timer, heartbeat_timer_handler, heartbeat_timer_stop);
// K_TIMER_DEFINE(blink_timer, blink_timer_handler, blink_timer_stop);
K_TIMER_DEFINE(five_S_timer, five_S_timer_handler, NULL);
K_TIMER_DEFINE(single_sample_ten_timer, single_sample_ten_timer_handler, NULL);
K_TIMER_DEFINE(single_sample_ninety_timer, single_sample_ninety_timer_handler, NULL);

K_TIMER_DEFINE(timer_adc_timer, timer_adc_handler, NULL);
static int timer_adc_sample_index = 0;  // Current sample index
static bool timer_adc_complete = false;  // Flag when sampling done
static int64_t timer_adc_start_time = 0;  // For timing measurements

void heartbeat_thread(void *, void *, void *); // defining thread_fn for heartbeat_thread
K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

// define kernel events
K_EVENT_DEFINE(button_events);

#define ADC_MEASURE_BUTTON_PRESS_EVENT BIT(0)
#define RESET_BUTTON_PRESS_EVENT BIT(1)
#define DIFF_ADC_BUTTON_PRESS_EVENT BIT(2)
#define FREQ_DOWN_BUTTON_PRESS_EVENT BIT(3)

/* Forward declaration of state table */
static const struct smf_state states[];

/* List of states */
enum state {INIT, ADC, DIFFADC, /*TIMERADC,*/ PWMSS, IDLE, ERROR};

/* User defined object */
struct s_object {
        /* This must be first */
        struct smf_ctx ctx;

        /* Other state specific data add here */
} s_obj;

// placeholder variables
// int condition_to_leave_blink_state = 0;
// int next_state = SLEEP_ENTRY;
int freq_now = LED_BLINK_FREQ_HZ;
int64_t off_start_time;
int64_t on_start_time;
int32_t on_period_ms;
int32_t off_period_ms;
int64_t five_S_period_start_time;
// int64_t five_S_period_stop_time;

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

    // set the PWM duty cycle (pulse length)
    // err = pwm_set_pulse_dt(&pwm1, pwm1.period/2); // 50% duty cycle (be careful with integer division)
    // if (err) {
    //     LOG_ERR("Could not set pwm1 driver.");
    //     smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    //     // change to an ERROR state
    // }
    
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
        return; // err;
    }

    // int ret;
    // check if interface is ready, checking one GPIO might be sufficient
    if (!device_is_ready(ADC_measure_button.port)) {
        LOG_ERR("gpio0 interface not ready.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return; //-1;  // exit code that will exit main()
    }

    // configure GPIO pin
    err = gpio_pin_configure_dt(&ADC_measure_button, GPIO_INPUT);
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
    err = gpio_pin_configure_dt(&diff_ADC_button, GPIO_INPUT);
    if (err < 0) {
        LOG_ERR("Cannot configure diff ADC button.");
        return; // err;
    }
    // err = gpio_pin_configure_dt(&freq_down_button, GPIO_INPUT);
    // if (err < 0) {
    //     LOG_ERR("Cannot configure freq down button.");
    //     return; // err;
    // }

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
    err = gpio_pin_interrupt_configure_dt(&ADC_measure_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to sw0/sleep button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    }
    err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to sw3/reset button.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    }
    err = gpio_pin_interrupt_configure_dt(&diff_ADC_button, GPIO_INT_EDGE_TO_ACTIVE); 
    if (err < 0) {
        LOG_ERR("Cannot attach callback to diff ADC button.");
    }
    // err = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
    // if (err < 0) {
    //     LOG_ERR("Cannot attach callback to freq down button.");
    //}
    // populate CB struct with information about the CB function and pin
    // Reset button could be in init
    // whenever we need to reenable a button after disableing (when we reenter blink state)
    gpio_init_callback(&ADC_measure_button_cb, ADC_measure_button_callback, BIT(ADC_measure_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&ADC_measure_button, &ADC_measure_button_cb);

    gpio_init_callback(&reset_button_cb, reset_button_callback, BIT(reset_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&reset_button, &reset_button_cb);

    gpio_init_callback(&diff_ADC_button_cb, diff_ADC_button_callback, BIT(diff_ADC_button.pin)); // associate callback with GPIO pin
    gpio_add_callback_dt(&diff_ADC_button, &diff_ADC_button_cb);

    // gpio_init_callback(&freq_down_button_cb, freq_down_button_callback, BIT(freq_down_button.pin)); // associate callback with GPIO pin

    // state = BLINK_ENTRY;  // transition to the next state

    smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);              
}

static void idle_run(void *o)
{
    // stay in idle until ADC read button is pressed
    uint32_t events = k_event_wait(&button_events, ADC_MEASURE_BUTTON_PRESS_EVENT | DIFF_ADC_BUTTON_PRESS_EVENT, true, K_FOREVER);
 
    if (events & ADC_MEASURE_BUTTON_PRESS_EVENT) {
        LOG_INF("ADC read button event detected in IDLE state.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[ADC]);
    }

    if (events & DIFF_ADC_BUTTON_PRESS_EVENT) {
        // LOG_INF("Diff ADC read button event detected in IDLE state.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[PWMSS]);
    }
}

static void pwm_ss_entry(void *o)
{
    gpio_pin_set_dt(&ivpump_led, 1);  // turn on ivpump LED to reference brightness
}

static void pwm_ss_run(void *o)
{
    struct adc_sequence sequence = {
        .buffer = &buf,
        .buffer_size = sizeof(buf),
    };

    LOG_INF("Measuring %s (channel %d)... ", adc_vadc.dev->name, adc_vadc.channel_id);
    (void)adc_sequence_init_dt(&adc_vadc, &sequence);
    
    int ret = adc_read(adc_vadc.dev, &sequence);
    if (ret < 0) {
        LOG_ERR("Could not read (%d)", ret);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return;
    }

    int32_t val_mv = buf;
    ret = adc_raw_to_millivolts_dt(&adc_vadc, &val_mv);
    if (ret < 0) {
        LOG_ERR("Buffer cannot be converted to mV; returning raw buffer value.");
    } else {
        LOG_INF("ADC Value (mV): %d", val_mv);
    }

    if (val_mv < 0) val_mv = 0;
    if (val_mv > 3000) val_mv = 3000;
    uint32_t pulse_ns = ((uint64_t)val_mv * pwm1.period) / 3000;
    uint32_t duty_percent = (val_mv * 100) / 3000;

    LOG_INF("Setting PWM: %d mV -> %u%% duty cycle (%u ns)", val_mv, duty_percent, pulse_ns);
    
    ret = pwm_set_pulse_dt(&pwm1, pulse_ns); // 50% duty cycle (be careful with integer division)
    // printf("PWM period: %d ns\n", pwm1.period);
    if (ret) {
        LOG_ERR("Could not set pwm1 driver.");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        // change to an ERROR state
    }
    smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
}

// static void timer_ADC_run(void *o)
// {
//     timer_adc_sample_index = 0;
//     timer_adc_complete = false;
//     timer_adc_start_time = k_uptime_get();

//     k_timer_start(&timer_adc_timer, K_MSEC(5), K_MSEC(5));  // 5 ms interval

//     int timeout_count = 0;
//     const int max_timeout = 3000;
//     while (!timer_adc_complete && timeout_count < max_timeout) {
//         k_msleep(10);  // Check every 10ms
//         timeout_count += 10;
//     }

//     if (!timer_adc_complete) {
//         LOG_ERR("Timer-based ADC sampling timeout after %d ms", timeout_count);
//         LOG_ERR("Only collected %d/%d samples", timer_adc_sample_index, BUFFER_ARRAY_LEN);
//         k_timer_stop(&timer_adc_timer);
//         smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
//         return;
//     }

//     int64_t actual_time = k_uptime_get() - timer_adc_start_time;
//     LOG_INF("Sampling completed in %lld ms (expected ~%d ms)", actual_time, BUFFER_ARRAY_LEN * 5);

//     if (timer_adc_sample_index != BUFFER_ARRAY_LEN) {
//         LOG_WRN("Expected %d samples but got %d", BUFFER_ARRAY_LEN, timer_adc_sample_index);
//     }

//     int num_cycles = calc_cycles(diff_buf, timer_adc_sample_index);
//     LOG_INF("Number of cycles detected: %d", num_cycles);

//     if (num_cycles > 0) {
//         int total_time_ms = timer_adc_sample_index * 5;
//         int freq_x100 = (num_cycles * 100000) / total_time_ms;
//         LOG_INF("Calculated frequency: %d.%02d Hz", freq_x100 / 100, freq_x100 % 100);
//     } else {
//         LOG_INF("No cycles detected; cannot calculate frequency.");
//     }
//     LOG_HEXDUMP_INF(&diff_buf, sizeof(diff_buf), "Timer ADC Raw Buffer Hexdump:");
//     smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
// }

static void diff_ADC_measure_entry(void *o)
{
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED to indicate ADC measurement state
    gpio_remove_callback_dt(&ADC_measure_button, &ADC_measure_button_cb); // disable ADC read button to avoid multiple presses during ADC read
    gpio_remove_callback_dt(&diff_ADC_button, &diff_ADC_button_cb); // disable diff ADC read button to avoid multiple presses during ADC read
}

static void diff_ADC_measure_run(void *o)
{
    // int32_t val_mv[BUFFER_ARRAY_LEN];  //note that adc_raw_to_millivolts_dt() takes a int32_t* to modify the value in place

    // callbackcount = 0; // reset callback count
    struct adc_sequence_options diff_options = {
            .extra_samplings = BUFFER_ARRAY_LEN - 1,  // -1 b/c first sample is already in the buffer
            .interval_us = 5000,  // 100 us between samples
            .callback = async_adc_callback,  // called after each sample is collected
    };

    struct adc_sequence diff_sequence = {
            .options = &diff_options,  // add the options to the sequence
            .buffer = &diff_buf,  // buf is now a pointer to the first index of an array
            .buffer_size = sizeof(diff_buf),  // need to specify the size of the buffer array in bytes

            /*  If the buffer is not global or local in scope, the buffer (array) name will just be a pointer to 
                the first element of the array!  The buffer_size will need to be calculated as the product of the 
                size (in bytes) of this first index and the length of the array (number of indices in the array)

            .buffer_size = BUFFER_ARRAY_LEN * sizeof(buf),  // non-global/local array scope
            */

    };
    
    // LOG_INF("Starting async ADC measurement on %s (channel %d)... ", adc_vdiff.dev->name, adc_vdiff.channel_id);

    (void)adc_sequence_init_dt(&adc_vdiff, &diff_sequence);
    k_poll_signal_init(&async_adc_signal);

    int ret;
    ret = adc_read_async(adc_vdiff.dev, &diff_sequence, &async_adc_signal);
    if (ret < 0) {
        LOG_ERR("Could not start ADC async read (%d)", ret);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
    } else {
        // LOG_INF("ADC async read started successfully.");
    }

    ret = k_poll(&async_adc_event, 1, K_MSEC(3000));  // wait up to 3 seconds for ADC read to complete

    if (ret == 0) {
        if (async_adc_event.state == K_POLL_STATE_SIGNALED) {
            LOG_INF("ADC sequence completed successfully");
            
            int signal_result; // 0 = success, negative = error code
            k_poll_signal_check(&async_adc_signal, &signal_result, &ret);
            
            if (ret < 0) {
                LOG_ERR("ADC sequence failed with error: %d", ret);
                smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
                return;
            }
        } else {
            LOG_ERR("Unexpected poll state: %d", async_adc_event.state);
            smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
            return;
        }
    } else if (ret == -EAGAIN) {
        LOG_ERR("ADC sequence timeout after 3 seconds");
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return;
    } else {
        LOG_ERR("k_poll error: %d", ret);
        smf_set_state(SMF_CTX(&s_obj), &states[ERROR]);
        return;
    }

    k_poll_signal_reset(&async_adc_signal);
    async_adc_event.state = K_POLL_STATE_NOT_READY;

    int num_cycles = calc_cycles(diff_buf, BUFFER_ARRAY_LEN);
    LOG_INF("Number of cycles detected: %d", num_cycles);
    if (num_cycles > 0) {
        int total_time_ms = BUFFER_ARRAY_LEN * 5;  // 5ms per sample
        int freq_x100 = (num_cycles * 100000) / total_time_ms;
        LOG_INF("Calculated frequency: %d.%02d Hz", freq_x100 / 100, freq_x100 % 100);
    } else {
        LOG_INF("No cycles detected; cannot calculate frequency.");
    }

    // // Conversion from raw ADC values to mV
    // for (int i = 0; i < BUFFER_ARRAY_LEN; i++) {
    //     val_mv[i] = diff_buf[i];  // val_mv is now the raw ADC value
    //     ret = adc_raw_to_millivolts_dt(&adc_vdiff, &val_mv[i]); // remember that the vadc struct containts all the DT parameters
    //     // val_mv now contains the ADC value in millivolts
    //     // add in some error checking
    //     if (ret < 0) {
    //         LOG_ERR("Buffer cannot be converted to mV; returning raw buffer value.");
    //     } else {
    //         LOG_INF("Diff ADC Sample %d (mV): %d", i, val_mv[i]);
    //     }
    // }

    // Hexdump
    LOG_HEXDUMP_INF(&diff_buf, sizeof(diff_buf), "Diff ADC Raw Buffer Hexdump:"); // pointer?
    // BUFFER_ARRAY_LEN*sizeof(diff_buf);

    smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);

}

static void diff_ADC_measure_exit(void *o)
{
    gpio_add_callback_dt(&ADC_measure_button, &ADC_measure_button_cb); // re-enable ADC read button callback
    gpio_add_callback_dt(&diff_ADC_button, &diff_ADC_button_cb); // re-enable diff ADC read button callback
}

static void ADC_measure_entry(void *o)
{
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED to indicate ADC measurement state
    gpio_remove_callback_dt(&ADC_measure_button, &ADC_measure_button_cb); // disable ADC read button to avoid multiple presses during ADC read
    gpio_remove_callback_dt(&diff_ADC_button, &diff_ADC_button_cb); // disable diff ADC read button to avoid multiple presses during ADC read
}

static void ADC_measure_run(void *o)
{
    struct adc_sequence sequence = {
        .buffer = &buf,
        .buffer_size = sizeof(buf), // bytes
    };

    LOG_INF("Measuring %s (channel %d)... ", adc_vadc.dev->name, adc_vadc.channel_id);

    (void)adc_sequence_init_dt(&adc_vadc, &sequence);

    int ret;
    ret = adc_read(adc_vadc.dev, &sequence);
    if (ret < 0) {
        LOG_ERR("Could not read (%d)", ret);
    } else {
        LOG_DBG("Raw ADC Buffer: %d", buf);
    }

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

    float blink_rate_hz = ((float)val_mv*4/3000) + 1; // map 0-3000 mV to 1-5 Hz
    float blink_interval_ms = 1000/(float)blink_rate_hz; // calculate interval time in ms
    on_period_ms = blink_interval_ms*0.1;
    off_period_ms = blink_interval_ms*0.9;

    k_timer_start(&single_sample_ninety_timer, K_MSEC(off_period_ms), K_NO_WAIT);
    off_start_time = k_uptime_get();  // get the current time in milliseconds
    k_timer_start(&five_S_timer, K_MSEC(BLINK_TIME_SINGLE_SAMPLE_MS), K_NO_WAIT);
    five_S_period_start_time = k_uptime_get();  // get the current time in milliseconds

    smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);

}

static void ADC_measure_exit(void *o)
{
    gpio_add_callback_dt(&ADC_measure_button, &ADC_measure_button_cb); // re-enable ADC read button callback
    gpio_add_callback_dt(&diff_ADC_button, &diff_ADC_button_cb); // re-enable diff ADC read button callback
}

static void error_entry(void *o)
{
    LOG_ERR("Entering error state!");  // logging module output
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
    gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
    gpio_pin_set_dt(&error_led, 1);  // turn on error LED
}

static void error_run(void *o)
{
    uint32_t events = k_event_wait(&button_events, RESET_BUTTON_PRESS_EVENT , true, K_FOREVER);
 
    if (events & RESET_BUTTON_PRESS_EVENT) {
        // freq_now = LED_BLINK_FREQ_HZ; // reset frequency to default
        // LOG_INF("Reset button pressed, freq reset to 2 hz.");  // logging module output
        smf_set_state(SMF_CTX(&s_obj), &states[IDLE]);
        // k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
    }
}

static void error_exit(void *o)
{
    gpio_pin_set_dt(&error_led, 0);  // turn off error LED
    // gpio_pin_set_dt(&ivpump_led, 1);  // turn off ivpump LED
    // gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
    
}

static const struct smf_state states[] = {
        [INIT] = SMF_CREATE_STATE(NULL, init_run, NULL, NULL, NULL),
        [IDLE] = SMF_CREATE_STATE(NULL, idle_run, NULL, NULL, NULL),
        [ADC] = SMF_CREATE_STATE(ADC_measure_entry, ADC_measure_run, ADC_measure_exit, NULL, NULL),
        [DIFFADC] = SMF_CREATE_STATE(diff_ADC_measure_entry, diff_ADC_measure_run, diff_ADC_measure_exit, NULL, NULL),
        // [TIMERADC] = SMF_CREATE_STATE(diff_ADC_measure_entry, timer_ADC_run, diff_ADC_measure_exit, NULL, NULL),
        [PWMSS] = SMF_CREATE_STATE(pwm_ss_entry, pwm_ss_run, NULL, NULL, NULL),  
        // [SLEEP] = SMF_CREATE_STATE(sleep_entry, sleep_run, sleep_exit, NULL, NULL),
        [ERROR] = SMF_CREATE_STATE(error_entry, error_run, error_exit, NULL, NULL),
};

int main(void)
{
    /* below are some functional examples to get you started, but this is 
       just a starting point, not a complete program! */

    smf_set_initial(SMF_CTX(&s_obj), &states[INIT]);
    while (1) {
        // run the state machine in this indefinite loop
        
        
        // int64_t current_time = k_uptime_get();  // get the current time in milliseconds
        // int64_t state_entry_time = 0;  // time at which we entered the current state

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
void ADC_measure_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, ADC_MEASURE_BUTTON_PRESS_EVENT);
    LOG_INF("ADC read button pressed.");  // logging module output 
    // sleep_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
    // k_event_clear(&button_events, SLEEP_BUTTON_PRESS_EVENT);
}

void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, RESET_BUTTON_PRESS_EVENT); 
    // reset_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

void diff_ADC_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, DIFF_ADC_BUTTON_PRESS_EVENT);
    // LOG_INF("Diff ADC read button pressed.");  // logging module output 
    // sleep_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

// void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
// {
//     k_event_post(&button_events, FREQ_DOWN_BUTTON_PRESS_EVENT);
//     LOG_INF("Frequency down button pressed.");  // logging module output 
//     // sleep_button_event = 1;  // conditional statement in main() can now do something based on the event detection
//                              // we can also use actual system kernel event flags, but this is simpler (for now)
// }

// void blink_timer_handler(struct k_timer *blink_timer){
//     gpio_pin_toggle_dt(&ivpump_led);
//     LOG_INF("IV Pump LED toggled.");  // logging module output
//     gpio_pin_toggle_dt(&buzzer_led);
//     LOG_INF("Buzzer LED toggled.");  // logging module output
//     // ivpump_led_status.illuminated = !ivpump_led_status.illuminated;
//     // buzzer_led_status.illuminated = !buzzer_led_status.illuminated;
//     // nothing to do here
// }
// void blink_timer_stop(struct k_timer *blink_timer){
//     gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
//     gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
//     // nothing to do here
// }

void five_S_timer_handler(struct k_timer *five_S_timer){
    k_timer_stop(&single_sample_ninety_timer); // stop the single sample timer
    k_timer_stop(&single_sample_ten_timer); // stop the single sample timer
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
    // five_S_period_stop_time = k_uptime_get();  // get the current time in milliseconds
    LOG_INF("Five second timer expired, run time = %lld ms.", k_uptime_get() - five_S_period_start_time);  // logging module output
}

void single_sample_ninety_timer_handler(struct k_timer *timer_work){
    gpio_pin_toggle_dt(&ivpump_led);  // OFF
    LOG_INF("Blink LED off for %lld ms", k_uptime_get() - off_start_time);  // logging module output
    k_timer_start(&single_sample_ten_timer, K_MSEC(on_period_ms), K_NO_WAIT);
    on_start_time = k_uptime_get();  // get the current time in milliseconds

}

void single_sample_ten_timer_handler(struct k_timer *timer_work){
    gpio_pin_toggle_dt(&ivpump_led);  // ON
    LOG_INF("Blink LED on for %lld ms", k_uptime_get() - on_start_time);  // logging module output
    k_timer_start(&single_sample_ninety_timer, K_MSEC(off_period_ms), K_NO_WAIT);
    off_start_time = k_uptime_get();  // get the current time in milliseconds
}

// void timer_adc_handler(struct k_timer *timer)
// {
//     // Check if collected all samples
//     if (timer_adc_sample_index >= BUFFER_ARRAY_LEN) {
//         LOG_WRN("Timer fired but sampling already complete");
//         k_timer_stop(&timer_adc_timer);
//         return;
//     }

//     // Configure single sample sequence (no extra_samplings)
//     struct adc_sequence single_sequence = {
//         .buffer = &diff_buf[timer_adc_sample_index],  // Point to current index
//         .buffer_size = sizeof(int16_t),  // Only one sample
//         .options = NULL,  // No special options
//     };

//     (void)adc_sequence_init_dt(&adc_vdiff, &single_sequence);

//     int ret = adc_read(adc_vdiff.dev, &single_sequence);
//     // if (ret < 0) {
//     //     LOG_ERR("Could not read (%d)", ret);
//     // } else {
//     //     LOG_DBG("Raw ADC Buffer: %d", buf);
//     // }

//     // Increment index
//     timer_adc_sample_index++;

//     // Check if sampling is complete
//     if (timer_adc_sample_index >= BUFFER_ARRAY_LEN) {
//         k_timer_stop(&timer_adc_timer);
//         timer_adc_complete = true;
//         int64_t elapsed_ms = k_uptime_get() - timer_adc_start_time;
//         LOG_INF("Timer-based ADC sampling complete: %d samples in %lld ms", BUFFER_ARRAY_LEN, elapsed_ms);
//     }
// }

void heartbeat_thread(void *, void *, void *) // defining thread_fn for heartbeat_thread
{
    while (1) {
        gpio_pin_set_dt(&heartbeat_led, 1);  // ON
        // LOG_INF("Heartbeat LED ON.");  // logging module output
        k_msleep(250);
        gpio_pin_set_dt(&heartbeat_led, 0);  // OFF
        // LOG_INF("Heartbeat LED OFF.");  // logging module output
        k_msleep(750);
        // do something periodically
    }
}
