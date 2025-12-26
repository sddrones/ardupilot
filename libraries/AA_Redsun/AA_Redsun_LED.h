#pragma once

#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_HAL/AP_HAL.h>

// Define the custom command ID for LED parameters
// Use the official user-defined command range (31000-31999)
// 31000-31014 are already defined officially, so start from 31015 available
#define MAV_CMD_LED_PARAMS 31015

class AA_Redsun_LED_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AA_Redsun_LED_Params(void);

    /* Do not allow copies */
    CLASS_NO_COPY(AA_Redsun_LED_Params);

    // LED parameter definitions
    AP_Int16 led_1c;  // LED 1 color
    AP_Int16 led_2c;  // LED 2 color
    AP_Int16 led_3c;  // LED 3 color
    AP_Int16 led_4c;  // LED 4 color
    AP_Int16 led_5c;  // LED 5 color
    AP_Int16 led_1t;  // LED 1 time
    AP_Int16 led_2t;  // LED 2 time
    AP_Int16 led_3t;  // LED 3 time
    AP_Int16 led_4t;  // LED 4 time
    AP_Int16 led_5t;  // LED 5 time
    AP_Int16 led_period;  // LED period
    AP_Int16 led_mode;
};

class AA_Redsun_LED {
public:
    AA_Redsun_LED();
    ~AA_Redsun_LED();

    // Get the parameter instance
    static AA_Redsun_LED_Params* get_params() {
        return _params;
    }

    // Initialize parameters（called from the main code, usually in setup()）
    void init();

    // Update function, called periodically from the main loop
    void update();

    // Get the singleton instance
    static AA_Redsun_LED* get_singleton() {
        return _singleton;
    }

private:
    static AA_Redsun_LED *_singleton;
    static AA_Redsun_LED_Params *_params;
    
    // Send all LED parameters（msg parameter is no longer needed）
    void send_led_params();
    
    // Send counter：number of sends required at power-on
    uint8_t _send_count;
    
    // Last send time（milliseconds）
    uint32_t _last_send_time_ms;
    
    // Send interval（milliseconds），default 500 ms
    static const uint32_t SEND_INTERVAL_MS = 500;
};

