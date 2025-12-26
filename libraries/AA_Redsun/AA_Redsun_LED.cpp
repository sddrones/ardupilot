#include "AA_Redsun_LED.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_Param/AP_Param.h>

// Parameter table definition
// Note: parameter names use "LED_" prefix so Mission Planner displays LED_1C, LED_2C etc.
const AP_Param::GroupInfo AA_Redsun_LED_Params::var_info[] = {
    // @Param: LED_1C
    // @DisplayName: LED 1 Color
    // @Description: LED 1 color value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("C1", 1, AA_Redsun_LED_Params, led_1c, 0),

    // @Param: LED_2C
    // @DisplayName: LED 2 Color
    // @Description: LED 2 color value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("C2", 2, AA_Redsun_LED_Params, led_2c, 0),

    // @Param: LED_3C
    // @DisplayName: LED 3 Color
    // @Description: LED 3 color value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("C3", 3, AA_Redsun_LED_Params, led_3c, 0),

    // @Param: LED_4C
    // @DisplayName: LED 4 Color
    // @Description: LED 4 color value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("C4", 4, AA_Redsun_LED_Params, led_4c, 0),

    // @Param: LED_5C
    // @DisplayName: LED 5 Color
    // @Description: LED 5 color value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("C5", 5, AA_Redsun_LED_Params, led_5c, 0),

    // @Param: LED_1T
    // @DisplayName: LED 1 Time
    // @Description: LED 1 time value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("T1", 6, AA_Redsun_LED_Params, led_1t, 0),

    // @Param: LED_2T
    // @DisplayName: LED 2 Time
    // @Description: LED 2 time value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("T2", 7, AA_Redsun_LED_Params, led_2t, 0),

    // @Param: LED_3T
    // @DisplayName: LED 3 Time
    // @Description: LED 3 time value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("T3", 8, AA_Redsun_LED_Params, led_3t, 0),

    // @Param: LED_4T
    // @DisplayName: LED 4 Time
    // @Description: LED 4 time value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("T4", 9, AA_Redsun_LED_Params, led_4t, 0),

    // @Param: LED_5T
    // @DisplayName: LED 5 Time
    // @Description: LED 5 time value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("T5", 10, AA_Redsun_LED_Params, led_5t, 0),

    // @Param: LED_PERIOD
    // @DisplayName: LED Period
    // @Description: LED period value
    // @Range: 0 65535
    // @User: Standard
    AP_GROUPINFO("PERIOD", 11, AA_Redsun_LED_Params, led_period, 0),

    // @Param: LED_MODE
    // @DisplayName: LED Mode
    // @Description: LED mode value
    // @Range: 0 1
    // @User: Standard
    AP_GROUPINFO("MODE", 12, AA_Redsun_LED_Params, led_mode, 0),

    AP_GROUPEND
};

AA_Redsun_LED_Params::AA_Redsun_LED_Params(void) {
    AP_Param::setup_object_defaults(this, var_info);
}

// Static member initialization
AA_Redsun_LED* AA_Redsun_LED::_singleton = nullptr;
AA_Redsun_LED_Params* AA_Redsun_LED::_params = nullptr;

AA_Redsun_LED::AA_Redsun_LED() {
    _singleton = this;
    if (_params == nullptr) {
        _params = new AA_Redsun_LED_Params();
    }
    // Initialize member variables
    _send_count = 0;
    _last_send_time_ms = 0;
}

AA_Redsun_LED::~AA_Redsun_LED() {
    // translated：usually do not delete _params，because the parameter system owns it
    if (_singleton == this) {
        _singleton = nullptr;
    }
}

void AA_Redsun_LED::init() {
    if (_params == nullptr) {
        _params = new AA_Redsun_LED_Params();
    }
    // Set five sends during initialization
    _send_count = 5;
    _last_send_time_ms = 0;
}

// Helper: pack two uint16_t values into one float
// The high 16 bits store the first value and the low 16 bits store the second value
static float pack_two_uint16_to_float(uint16_t high, uint16_t low) {
    union {
        uint32_t u32;
        float f;
    } converter;
    converter.u32 = ((uint32_t)high << 16) | (uint32_t)low;
    return converter.f;
}

void AA_Redsun_LED::send_led_params() {
    // Look up parameter values through the AP_Param system
    enum ap_var_type ptype;
    uint16_t led_1c_val = 0, led_2c_val = 0, led_3c_val = 0, led_4c_val = 0, led_5c_val = 0;
    uint16_t led_1t_val = 0, led_2t_val = 0, led_3t_val = 0, led_4t_val = 0, led_5t_val = 0;
    uint16_t led_period_val = 0, led_mode_val = 0, sysid_val = 0;
    
    // Find all LED parameters（using the AP_Int16 type）
    AP_Param *p;
    p = AP_Param::find("LED_C1", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_1c_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_C2", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_2c_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_C3", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_3c_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_C4", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_4c_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_C5", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_5c_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_T1", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_1t_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_T2", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_2t_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_T3", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_3t_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_T4", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_4t_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_T5", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_5t_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_PERIOD", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_period_val = (uint16_t)int16_param->get();
    }
    p = AP_Param::find("LED_MODE", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        led_mode_val = (uint16_t)int16_param->get();
    }

    p = AP_Param::find("SYSID_THISMAV", &ptype);
    if (p != nullptr && ptype == AP_PARAM_INT16) {
        AP_Int16* int16_param = static_cast<AP_Int16*>(p);
        sysid_val = (uint16_t)int16_param->get();
    }

    // Pack 11 uint16_t parameters into seven floats（each float stores two uint16_t values）
    // param1: led_1c (high 16 bits) + led_2c (low 16 bits)
    // param2: led_3c (high 16 bits) + led_4c (low 16 bits)
    // param3: led_5c (high 16 bits) + led_1t (low 16 bits)
    // param4: led_2t (high 16 bits) + led_3t (low 16 bits)
    // param5: led_4t (high 16 bits) + led_5t (low 16 bits)
    // param6: led_period (high 16 bits) + led_mode (low 16 bits)
    // param7: 0
    float param1 = pack_two_uint16_to_float(led_1c_val, led_2c_val);
    float param2 = pack_two_uint16_to_float(led_3c_val, led_4c_val);
    float param3 = pack_two_uint16_to_float(led_5c_val, led_1t_val);
    float param4 = pack_two_uint16_to_float(led_2t_val, led_3t_val);
    float param5 = pack_two_uint16_to_float(led_4t_val, led_5t_val);
    float param6 = pack_two_uint16_to_float(led_period_val, led_mode_val);
    float param7 = pack_two_uint16_to_float(0, 0);

    // Get all available GCS channels and send（broadcast send，sysid=0, compid=0）
    for (uint8_t i = 0; i < MAVLINK_COMM_NUM_BUFFERS; i++) {
        GCS_MAVLINK *gcs_chan = gcs().chan(i);
        if (gcs_chan != nullptr) {
            mavlink_channel_t mavlink_chan = (mavlink_channel_t)(MAVLINK_COMM_0 + i);
            
            // Pack all 11 parameters into one COMMAND_LONG message
            mavlink_msg_command_long_send(
                mavlink_chan,
                sysid_val,      // target system ID（0translated）
                2,              // target component ID（0translated）
                MAV_CMD_LED_PARAMS,  // command ID
                0,              // confirmation = 0
                param1,         // param1: LED_1C (high 16 bits) + LED_2C (low 16 bits)
                param2,         // param2: LED_3C (high 16 bits) + LED_4C (low 16 bits)
                param3,         // param3: LED_5C (high 16 bits) + LED_1T (low 16 bits)
                param4,         // param4: LED_2T (high 16 bits) + LED_3T (low 16 bits)
                param5,         // param5: LED_4T (high 16 bits) + LED_5T (low 16 bits)
                param6,         // param6: LED_PERIOD (high 16 bits) + LED_MODE (low 16 bits)
                param7          // param7: 0
            );
        }
    }
}

void AA_Redsun_LED::update() {
    // If more sends are still required
    if (_send_count > 0) {
        uint32_t now = AP_HAL::millis();
        
        // Check whether it is time to send（first send or interval elapsed）
        if (_last_send_time_ms == 0 || (now - _last_send_time_ms >= SEND_INTERVAL_MS)) {
            send_led_params();
            _send_count--;
            _last_send_time_ms = now;
        }
    }
}

