// d:\test\MyFlight\ardupilot20240710\libraries\AA_Redsun\AA_Redsun_CAN.h
#pragma once

#include <AP_Param/AP_Param.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>
#include <hal.h>
#include "AA_Redsun_AT32Serial.h"

// Thread priority definition（refer to APM_IO_PRIORITY）
#define AA_CAN_THREAD_PRIORITY (NORMALPRIO + 2)
#define AA_CAN_THREAD_STACK_SIZE 1024

class AA_Redsun_CAN_Params {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AA_Redsun_CAN_Params(void);

    /* Do not allow copies */
    CLASS_NO_COPY(AA_Redsun_CAN_Params);

    // CAN parameter definitions
    AP_Int8 can_interface;   // CAN interface selection (0=CAN1, 1=CAN2)
    AP_Int32 can_bitrate;    // CAN bitrate (10000-1000000)
    AP_Int8 can_enabled;     // Whether CAN is enabled
};

class AA_Redsun_CAN {
public:
    friend class AP_BattMonitor_RedsunCAN;
    friend class AA_Redsun_AT32Serial;

    AA_Redsun_CAN();
    ~AA_Redsun_CAN();

    // Get the parameter instance
    static AA_Redsun_CAN_Params* get_params() {
        return _params;
    }

    // Initialize the CAN interface
    bool init();

    // Update function, processes received CAN frames（must be called in the main loop）
    void update();

    // Get the singleton instance
    static AA_Redsun_CAN* get_singleton() {
        return _singleton;
    }

    // Send CAN frame（standard frame）
    int16_t send_frame_std(uint32_t can_id, const uint8_t* data, uint8_t len);

    // Send CAN frame（extended frame）
    int16_t send_frame_ext(uint32_t can_id, const uint8_t* data, uint8_t len);

    // Send CAN frame（generic interface）
    int16_t send_frame(const AP_HAL::CANFrame& frame);

    // Register the receive callback function（callback runs in the main loop, not interrupt context）
    typedef void (*ReceiveCallback)(uint32_t can_id, const uint8_t* data, uint8_t len, bool is_extended);
    void register_receive_callback(ReceiveCallback cb);

private:
    static AA_Redsun_CAN* _singleton;
    static AA_Redsun_CAN_Params* _params;

    // CAN interface pointer
    AP_HAL::CANIface* _can_iface;

    // Receive callback function
    ReceiveCallback _receive_cb;

    // translated
    uint32_t _last_update_ms;

    // Update interval（milliseconds）
    static const uint32_t UPDATE_INTERVAL_MS = 10;

    // Thread related
    static THD_WORKING_AREA(_can_thread_wa, AA_CAN_THREAD_STACK_SIZE);
    static thread_t* _can_thread_ctx;
    static THD_FUNCTION(_can_thread, arg);

    // Thread running flag
    bool _thread_running;

    // Receive buffer（used for push from the interrupt）
    ObjectBuffer<AP_HAL::CANFrame> _rx_buffer;
};