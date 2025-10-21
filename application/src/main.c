#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h> 
#include <zephyr/logging/log.h>  // needs CONFIG_LOG=y in your prj.conf
// #include <zephyr/drivers/adc.h> // CONFIG_ADC=y
// #include <zephyr/drivers/pwm.h> // CONFIG_PWM=y
// #include <zephyr/smf.h> // CONFIG_SMF=y

LOG_MODULE_REGISTER(main, LOG_LEVEL_DBG);

// define macros 
#define HEARTBEAT_TOGGLE_INTERVAL_MS 500 // 1 Hz blink rate
#define FREQ_UPPER_LIMIT_HZ 5
#define FREQ_LOWER_LIMIT_HZ 1
#define LED_BLINK_FREQ_HZ 2 // 2 Hz = 250 ms interval --> 500/FREQ
#define FREQ_UP_INC_HZ 1
#define FREQ_DOWN_INC_HZ 1

// declare function prototypes

// define globals and DT-based hardware structs
//static const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
const struct gpio_dt_spec sleep_button = GPIO_DT_SPEC_GET(DT_ALIAS(sleepbutton), gpios);
const struct gpio_dt_spec reset_button = GPIO_DT_SPEC_GET(DT_ALIAS(resetbutton), gpios);
const struct gpio_dt_spec freq_up_button = GPIO_DT_SPEC_GET(DT_ALIAS(frequpbutton), gpios);
const struct gpio_dt_spec freq_down_button = GPIO_DT_SPEC_GET(DT_ALIAS(freqdownbutton), gpios);

const struct gpio_dt_spec heartbeat_led = GPIO_DT_SPEC_GET(DT_ALIAS(heartbeat), gpios);
const struct gpio_dt_spec ivpump_led = GPIO_DT_SPEC_GET(DT_ALIAS(ivpump), gpios);
const struct gpio_dt_spec buzzer_led = GPIO_DT_SPEC_GET(DT_ALIAS(buzzer), gpios);
const struct gpio_dt_spec error_led = GPIO_DT_SPEC_GET(DT_ALIAS(error), gpios);

bool sleep_button_event = 0;  // flag to indicate that the sleep button has been pressed
bool reset_button_event = 0;  // flag to indicate that the reset button has been pressed
bool freq_up_button_event = 0;  // flag to indicate that the freq up button has been pressed
bool freq_down_button_event = 0;  // flag to indicate that the freq down button has been pressed

// define callback functions
void sleep_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void reset_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_up_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);
void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins);

// initialize GPIO Callback Structs
static struct gpio_callback sleep_button_cb;  // example; need one per callback (button)  
static struct gpio_callback reset_button_cb;  // example; need one per callback (button)
static struct gpio_callback freq_up_button_cb;  // example; need one per callback (button)  
static struct gpio_callback freq_down_button_cb;  // example; need one per callback (button)

// define timers
// void heartbeat_timer_handler(struct k_timer *heartbeat_timer);
// void heartbeat_timer_stop(struct k_timer *heartbeat_timer);
// void heartbeat_timer_work_handler(struct k_work *timer_work);
void blink_timer_handler(struct k_timer *blink_timer);
void blink_timer_stop(struct k_timer *blink_timer);
// void blink_timer_work_handler(struct k_work *timer_work);

// K_TIMER_DEFINE(heartbeat_timer, heartbeat_timer_handler, heartbeat_timer_stop);
K_TIMER_DEFINE(blink_timer, blink_timer_handler, blink_timer_stop);

void heartbeat_thread(void *, void *, void *); // defining thread_fn for heartbeat_thread
K_THREAD_DEFINE(heartbeat_thread_id, 1024, heartbeat_thread, NULL, NULL, NULL, 5, 0, 0);

// define kernel events
K_EVENT_DEFINE(button_events);

#define SLEEP_BUTTON_PRESS_EVENT BIT(0)
#define RESET_BUTTON_PRESS_EVENT BIT(1)
#define FREQ_UP_BUTTON_PRESS_EVENT BIT(2)
#define FREQ_DOWN_BUTTON_PRESS_EVENT BIT(3)

void button_events_thread(void *, void *, void *); // defining thread_fn for button_event_thread
K_THREAD_DEFINE(button_event_thread_id, 1024, button_events_thread, NULL, NULL, NULL, 3, 0, 0);

// void sleep_thread(void *, void *, void *); // defining thread_fn for sleep_thread
// void reset_thread(void *, void *, void *); // defining thread_fn for reset_thread
// void freq_up_thread(void *, void *, void *); // defining thread_fn for freq_up_thread
// void freq_down_thread(void *, void *, void *); // defining thread_fn for freq_down_thread
// K_THREAD_DEFINE(sleep_thread_id, 1024, sleep_thread, NULL, NULL, NULL, 2, 0, 0);
// K_THREAD_DEFINE(reset_thread_id, 1024, reset_thread, NULL, NULL, NULL, 1, 0, 0);
// K_THREAD_DEFINE(freq_up_thread_id, 1024, freq_up_thread, NULL, NULL, NULL, 3, 0, 0);
// K_THREAD_DEFINE(freq_down_thread_id, 1024, freq_down_thread, NULL, NULL, NULL, 4, 0, 0);

/* Forward declaration of state table */
static const struct smf_state states[];

/* List of states */
enum states { INIT, S0, S1 };

/* User defined object */
struct s_object {
        /* This must be first */
        struct smf_ctx ctx;

        /* Other state specific data add here */
} s_obj;

// define states for state machine (THESE ARE ONLY PLACEHOLDERS)
// enum states {INIT, BLINK_ENTRY, BLINK_RUN, BLINK_EXIT, SLEEP_ENTRY, SLEEP_RUN, SLEEP_EXIT, ERROR_ENTRY, ERROR_RUN, ERROR_EXIT};
// int state = INIT; // initial state

struct led {
    int64_t toggle_time;  // int64_t b/c time functions in Zephyr use this type
    bool illuminated; // state of the LED (on/off)
};

struct led heartbeat_led_status = {
    .toggle_time = 0,
    .illuminated = false
};

struct led ivpump_led_status = {
    .toggle_time = 0,
    .illuminated = false
};

struct led buzzer_led_status = {
    .toggle_time = 0,
    .illuminated = false
};

// struct led heartbeat_led_status = {
//     .toggle_time = 0,
//     .illuminated = false
// };

// placeholder variables
int condition_to_leave_blink_state = 0;
// int next_state = SLEEP_ENTRY;
int freq_now = LED_BLINK_FREQ_HZ;


int main(void)
{
    /* below are some functional examples to get you started, but this is 
       just a starting point, not a complete program! */


    while (1) {
        // run the state machine in this indefinite loop

        // some useful functions
        // gpio_pin_toggle_dt() - toggle the state of a pin (e.g. gpio_pin_toggle_dt(&led0))
    
        int64_t current_time = k_uptime_get();  // get the current time in milliseconds
        // int64_t state_entry_time = 0;  // time at which we entered the current state

        switch (state) {
            case INIT:
                // check if interface is ready, checking one GPIO might be sufficient
                if (!device_is_ready(sleep_button.port)) {
                    LOG_ERR("gpio0 interface not ready.");  // logging module output
                    return -1;  // exit code that will exit main()
                }

                // configure GPIO pin
                int err = gpio_pin_configure_dt(&sleep_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure sleep button.");
                    return err;
                }
                err = gpio_pin_configure_dt(&reset_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure reset button.");
                    return err;
                }
                err = gpio_pin_configure_dt(&freq_up_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure freq up button.");
                    return err;
                }
                err = gpio_pin_configure_dt(&freq_down_button, GPIO_INPUT);
                if (err < 0) {
                    LOG_ERR("Cannot configure freq down button.");
                    return err;
                }

                err = gpio_pin_configure_dt(&heartbeat_led, GPIO_OUTPUT_ACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure heartbeat LED.");
                    return err;
                }
                err = gpio_pin_configure_dt(&ivpump_led, GPIO_OUTPUT_ACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure ivpump LED.");
                    return err;
                }
                err = gpio_pin_configure_dt(&buzzer_led, GPIO_OUTPUT_INACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure buzzer LED.");
                    return err;
                }
                err = gpio_pin_configure_dt(&error_led, GPIO_OUTPUT_INACTIVE);
                if (err < 0) {
                    LOG_ERR("Cannot configure error LED.");
                    return err;
                }

                // associate callback with GPIO pin
                // trigger on transition from INACTIVE -> ACTIVE; ACTIVE could be HIGH or LOW
                err = gpio_pin_interrupt_configure_dt(&sleep_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw0/sleep button.");
                }
                err = gpio_pin_interrupt_configure_dt(&reset_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to sw3/reset button.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_up_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to freq up button.");
                }
                err = gpio_pin_interrupt_configure_dt(&freq_down_button, GPIO_INT_EDGE_TO_ACTIVE); 
                if (err < 0) {
                    LOG_ERR("Cannot attach callback to freq down button.");
                }
                // populate CB struct with information about the CB function and pin
                // Reset button could be in init
                // whenever we need to reenable a button after disableing (when we reenter blink state)
                gpio_init_callback(&sleep_button_cb, sleep_button_callback, BIT(sleep_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&sleep_button, &sleep_button_cb);

                gpio_init_callback(&reset_button_cb, reset_button_callback, BIT(reset_button.pin)); // associate callback with GPIO pin
                gpio_add_callback_dt(&reset_button, &reset_button_cb);

                gpio_init_callback(&freq_up_button_cb, freq_up_button_callback, BIT(freq_up_button.pin)); // associate callback with GPIO pin

                gpio_init_callback(&freq_down_button_cb, freq_down_button_callback, BIT(freq_down_button.pin)); // associate callback with GPIO pin

                state = BLINK_ENTRY;  // transition to the next state
                break;

            // case INIT_EXIT:
            //     state = BLINK_ENTRY;
            //     break;

            case BLINK_ENTRY:
                // do something on upon first entering the awake state
                // populate CB struct with information about the CB function and pin
                // Reset button could be in init
                // whenever we need to reenable a button after disableing (when we reenter blink state)
                LOG_INF("Entering blink state.");  // logging module output
                gpio_add_callback_dt(&freq_up_button, &freq_up_button_cb);
                gpio_add_callback_dt(&freq_down_button, &freq_down_button_cb);
                state = BLINK_RUN;  // transition to the next state
                // k_timer_start(&heartbeat_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS));
                k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
                gpio_pin_set_dt(&ivpump_led, 1);  // turn on ivpump LED
                gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz

                break;

            case BLINK_RUN:
                // do something
                // state_entry_time = current_time;
                // ivpump_led_status.toggle_time = current_time;
                // if (current_time - heartbeat_led_status.toggle_time > HEARTBEAT_TOGGLE_INTERVAL_MS) {
                //     gpio_pin_toggle_dt(&heartbeat_led);
                //     LOG_INF("Heartbeat LED toggled.");  // logging module output
                //     heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;
                //     // gpio_pin_set_dt() - explicitly set the state of a pin (e.g. gpio_pin_set_dt(&led0, 1))
                //     heartbeat_led_status.toggle_time = current_time;
                // }


                ivpump_led_status.illuminated = false;

                buzzer_led_status.illuminated = true;
                // gpio_pin_set_dt(&buzzer_led, 1);
                
                // if (current_time - ivpump_led_status.toggle_time > HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now) {
                //     gpio_pin_toggle_dt(&ivpump_led);
                //     LOG_INF("IV Pump LED toggled.");  // logging module output
                //     gpio_pin_toggle_dt(&buzzer_led);
                //     LOG_INF("Buzzer LED toggled.");  // logging module output
                //     ivpump_led_status.illuminated = !ivpump_led_status.illuminated;
                //     buzzer_led_status.illuminated = !buzzer_led_status.illuminated;
                //     // gpio_pin_set_dt() - explicitly set the state of a pin (e.g. gpio_pin_set_dt(&led0, 1))
                //     ivpump_led_status.toggle_time = current_time;
                // }                
                // break;  // break out of the switch statement without evaluating other cases

                // if (freq_up_button_event) {
                //     LOG_INF("Freq up button pressed.");  // logging module output
                //     if (freq_now < FREQ_UPPER_LIMIT_HZ) {
                //         freq_now += FREQ_UP_INC_HZ;
                //         LOG_INF("Frequency increased to %d Hz", freq_now);  // logging module output
                //         k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
                //     } else {
                //         condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                //         next_state = ERROR_ENTRY;
                //         LOG_WRN("Frequency at upper limit, cannot increase further.");  // logging module output
                //     }
                //     freq_up_button_event = 0;  // clear the event after taking action
                // }

                // if (freq_down_button_event) {
                //     LOG_INF("Freq down button pressed.");  // logging module output
                //     if (freq_now > FREQ_LOWER_LIMIT_HZ) {
                //         freq_now -= FREQ_DOWN_INC_HZ;
                //         LOG_INF("Frequency decreased to %d Hz", freq_now);  // logging module output
                //         k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
                //     } else {
                //         condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                //         next_state = ERROR_ENTRY;
                //         LOG_WRN("Frequency at lower limit, cannot decrease further.");  // logging module output
                //     }
                //     freq_down_button_event = 0;  // clear the event after taking action
                // }

                // if (sleep_button_event) {
                //     k_event_post(&button_events, SLEEP_BUTTON_PRESS_EVENT); // should I set the BIT back to false?
                    // do something based on the event
                    // LOG_INF("Sleep button pressed.");  // logging module output
                    // condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                    // next_state = SLEEP_ENTRY;
                    // sleep_button_event = 0;  // clear the event after taking action
                    // k_event_clear(&button_events, SLEEP_BUTTON_PRESS_EVENT);
                // } // if (SLEEP_BUTTON_PRESS_EVENT)

                // if (reset_button_event) {
                //     // do something based on the event
                //     // state = SLEEP_ENTRY;
                //     freq_now = LED_BLINK_FREQ_HZ; // reset frequency to default
                //     LOG_INF("Reset button pressed, freq reset to 2 hz.");  // logging module output
                //     reset_button_event = 0;  // clear the event after taking action
                //     next_state = BLINK_ENTRY; // stay in blink state
                // }

                if (condition_to_leave_blink_state) {
                    state = BLINK_EXIT;  // transition to the next state
                }
                
                break;

            case BLINK_EXIT:
                gpio_remove_callback_dt(&freq_up_button, &freq_up_button_cb);
                gpio_remove_callback_dt(&freq_down_button, &freq_down_button_cb);
                
                k_timer_stop(&blink_timer);
                // do something on exit from the awake state
                condition_to_leave_blink_state = 0; // reset the condition variable
                state = next_state;  // transition to the next state
                break;

            case SLEEP_ENTRY:
                // want to change what the buttons do in a different state?
                // gpio_remove_callback_dt(button_gpio_struct, &original_button_cb);
                // gpio_add_callback_dt(button_gpio_struct, &new_button_cb);
            
                // OR, want to disable the button entirely?
                // gpio_pin_interrupt_configure_dt(&sw0, GPIO_INT_DISABLE);
                LOG_WRN("Entering sleep state!");  // logging module output
                gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
                gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
                gpio_pin_set_dt(&error_led, 0);  // turn on error LED  

                freq_now;

                state = SLEEP_RUN;  // transition to the next state
                break;

            case SLEEP_RUN:
                // LOG_INF("In sleep state...");  // logging module output
                // if (current_time - heartbeat_led_status.toggle_time > HEARTBEAT_TOGGLE_INTERVAL_MS) {
                //     gpio_pin_toggle_dt(&heartbeat_led);
                //     LOG_INF("Heartbeat LED toggled.");  // logging module output
                //     heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;
                //     // gpio_pin_set_dt() - explicitly set the state of a pin (e.g. gpio_pin_set_dt(&led0, 1))
                //     heartbeat_led_status.toggle_time = current_time;
                // }

                // if (sleep_button_event) {
                //     // do something based on the event
                //     LOG_INF("Sleep button pressed, resume blinking.");  // logging module output
                //     LOG_INF("Frequency remains at %d Hz", freq_now);  // logging module output
                //     condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                //     next_state = BLINK_ENTRY;
                //     sleep_button_event = 0;  // clear the event after taking action
                // }

                // if (reset_button_event) {
                //     // do something based on the event
                //     // state = SLEEP_ENTRY;
                //     freq_now = LED_BLINK_FREQ_HZ; // reset frequency to default
                //     LOG_INF("Reset button pressed, freq reset to %d hz.", freq_now);  // logging module output
                //     reset_button_event = 0;  // clear the event after taking action
                //     condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                //     next_state = BLINK_ENTRY; // stay in blink state
                // }
                
                if (condition_to_leave_blink_state) {
                    state = SLEEP_EXIT;  // transition to the next state
                }
                // do something
                break;

            case SLEEP_EXIT:
                gpio_pin_set_dt(&ivpump_led, 1);  // turn off ivpump LED
                gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
                state = next_state;  // transition to the next state
                break;// do something on exit from the sleep state

            case ERROR_ENTRY:
                LOG_ERR("Entering error state!");  // logging module output
                gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
                gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
                gpio_pin_set_dt(&error_led, 1);  // turn on error LED  
            // gpio_remove_callback_dt(&sleep_button, &sleep_button_cb);
                // do something on upon first entering the error state
                state = ERROR_RUN;  // transition to the next state
                break;
            
            case ERROR_RUN:
                // if (current_time - heartbeat_led_status.toggle_time > HEARTBEAT_TOGGLE_INTERVAL_MS) {
                //     gpio_pin_toggle_dt(&heartbeat_led);
                //     LOG_INF("Heartbeat LED toggled.");  // logging module output
                //     heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;
                //     // gpio_pin_set_dt() - explicitly set the state of a pin (e.g. gpio_pin_set_dt(&led0, 1))
                //     heartbeat_led_status.toggle_time = current_time;
                // }

                // if (reset_button_event) {
                //     // do something based on the event
                //     // state = SLEEP_ENTRY;
                //     freq_now = LED_BLINK_FREQ_HZ; // reset frequency to default
                //     LOG_INF("Reset button pressed, freq reset to 2 hz.");  // logging module output
                //     reset_button_event = 0;  // clear the event after taking action
                //     state = ERROR_EXIT;
                //     next_state = BLINK_ENTRY; // stay in blink state
                // }

                // do something
                break;  // break out of the switch statement without evaluating other cases
            
            case ERROR_EXIT:
                // do something on exit from the error state
                gpio_pin_set_dt(&error_led, 0);  // turn off error LED
                gpio_pin_set_dt(&ivpump_led, 1);  // turn off ivpump LED
                gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
                state = next_state;  // transition to the next state
                break;

            default:
                // handle unexpected state
                break;
        }

        // test for the callback event state in your code
        // if (sleep_button_event) {
        //     // do something based on the event
        //     state = SLEEP_ENTRY;
        //     sleep_button_event = 0;  // clear the event after taking action
        // } 

    
        k_msleep(10);  // include a very short sleep statement to allow any LOG messages to be printed
    }
}

// define callback functions
void sleep_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, SLEEP_BUTTON_PRESS_EVENT); 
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

void freq_up_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, FREQ_UP_BUTTON_PRESS_EVENT);
    // freq_up_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

void freq_down_button_callback(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
    k_event_post(&button_events, FREQ_DOWN_BUTTON_PRESS_EVENT);
    // freq_down_button_event = 1;  // conditional statement in main() can now do something based on the event detection
                             // we can also use actual system kernel event flags, but this is simpler (for now)
}

// define timer callback functions
// void heartbeat_timer_handler(struct k_timer *heartbeat_timer){
//     gpio_pin_toggle_dt(&heartbeat_led);
//     LOG_INF("Heartbeat LED toggled.");  // logging module output
//     heartbeat_led_status.illuminated = !heartbeat_led_status.illuminated;
// }
// void heartbeat_timer_stop(struct k_timer *heartbeat_timer){
//     // nothing to do here
// }
void blink_timer_handler(struct k_timer *blink_timer){
    gpio_pin_toggle_dt(&ivpump_led);
    LOG_INF("IV Pump LED toggled.");  // logging module output
    gpio_pin_toggle_dt(&buzzer_led);
    LOG_INF("Buzzer LED toggled.");  // logging module output
    ivpump_led_status.illuminated = !ivpump_led_status.illuminated;
    buzzer_led_status.illuminated = !buzzer_led_status.illuminated;
    // nothing to do here
}
void blink_timer_stop(struct k_timer *blink_timer){
    gpio_pin_set_dt(&ivpump_led, 0);  // turn off ivpump LED
    gpio_pin_set_dt(&buzzer_led, 0);  // turn off buz
    // nothing to do here
}

void heartbeat_thread(void *, void *, void *) // defining thread_fn for heartbeat_thread
{
    while (1) {
        gpio_pin_set_dt(&heartbeat_led, 1);  // ON
        LOG_INF("Heartbeat LED ON.");  // logging module output
        k_msleep(250);
        gpio_pin_set_dt(&heartbeat_led, 0);  // OFF
        LOG_INF("Heartbeat LED OFF.");  // logging module output
        k_msleep(750);
        // do something periodically
    }
}

void button_events_thread(void *, void *, void *)
{
    while (1) {
        button_events.events = k_event_wait(&button_events, SLEEP_BUTTON_PRESS_EVENT | RESET_BUTTON_PRESS_EVENT | FREQ_UP_BUTTON_PRESS_EVENT | FREQ_DOWN_BUTTON_PRESS_EVENT, true, K_FOREVER); // true, K_FOREVER

        if (button_events.events &SLEEP_BUTTON_PRESS_EVENT) {
            
            if (state == BLINK_RUN) {
                LOG_INF("Sleep button pressed.");  // logging module output
                condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                next_state = SLEEP_ENTRY;
            } else if (state == SLEEP_RUN)   {
                LOG_INF("Sleep button pressed, resume blinking.");  // logging module output
                LOG_INF("Frequency remains at %d Hz", freq_now);  // logging module output
                condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                next_state = BLINK_ENTRY; // if we are in sleep state, go back to blink state
            }
            // k_event_clear(&button_events, SLEEP_BUTTON_PRESS_EVENT);

        }
        if (button_events.events & RESET_BUTTON_PRESS_EVENT) {
            freq_now = LED_BLINK_FREQ_HZ; // reset frequency to default
            LOG_INF("Reset button pressed, freq reset to 2 hz.");  // logging module output
            // reset_button_event = 0;  // clear the event after taking action
            next_state = BLINK_ENTRY;
            state = ERROR_EXIT; // if we are in sleep state, go back to blink state
            k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
            // k_event_clear(&button_events, RESET_BUTTON_PRESS_EVENT);
        }
        if (button_events.events & FREQ_UP_BUTTON_PRESS_EVENT) {
            LOG_INF("Freq up button pressed.");  // logging module output
            if (freq_now < FREQ_UPPER_LIMIT_HZ) {
                freq_now += FREQ_UP_INC_HZ;
                LOG_INF("Frequency increased to %d Hz", freq_now);  // logging module output
                k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
            } else {
                condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                next_state = ERROR_ENTRY;
                LOG_WRN("Frequency at upper limit, cannot increase further.");  // logging module output
            }
        }
        if (button_events.events & FREQ_DOWN_BUTTON_PRESS_EVENT) {
            LOG_INF("Freq down button pressed.");  // logging module output
            if (freq_now > FREQ_LOWER_LIMIT_HZ) {
                freq_now -= FREQ_DOWN_INC_HZ;
                LOG_INF("Frequency decreased to %d Hz", freq_now);  // logging module output
                k_timer_start(&blink_timer, K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now), K_MSEC(HEARTBEAT_TOGGLE_INTERVAL_MS/freq_now));
            } else {
                condition_to_leave_blink_state = 1;  // just to demonstrate state transition
                next_state = ERROR_ENTRY;
                LOG_WRN("Frequency at lower limit, cannot decrease further.");  // logging module output
            }
        }
    }
}

// void sleep_thread(void *, void *, void *) // defining thread_fn for sleep_thread
// {
//     while (button_events(SLEEP_BUTTON_PRESS_EVENT)) {
//         // do something periodically
        
//     }
// }