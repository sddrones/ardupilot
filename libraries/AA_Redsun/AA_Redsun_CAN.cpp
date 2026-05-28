// d:\test\MyFlight\ardupilot20240710\libraries\AA_Redsun\AA_Redsun_CAN.cpp
#include "AA_Redsun_CAN.h"
#include <AP_HAL/AP_HAL.h>
#include <hal.h>
#include <GCS_MAVLink/gcs.h>
#include <AP_BattMonitor/AP_BattMonitor_RedsunCAN.h>
#include "AA_Redsun_CAN_type.h"

extern const AP_HAL::HAL& hal;

// Thread workspace and context initialization
THD_WORKING_AREA(AA_Redsun_CAN::_can_thread_wa, AA_CAN_THREAD_STACK_SIZE);
thread_t* AA_Redsun_CAN::_can_thread_ctx = nullptr;

// Parameter table definition
const AP_Param::GroupInfo AA_Redsun_CAN_Params::var_info[] = {
    // @Param: CAN_IFACE
    // @DisplayName: CAN Interface
    // @Description: CAN interface selection (0=CAN1, 1=CAN2)
    // @Range: 0 1
    // @User: Standard
    AP_GROUPINFO("IFACE", 1, AA_Redsun_CAN_Params, can_interface, 0),

    // @Param: CAN_BITRATE
    // @DisplayName: CAN Bitrate
    // @Description: CAN bit rate in bps (10000-1000000)
    // @Range: 10000 1000000
    // @User: Standard
    AP_GROUPINFO("BITRATE", 2, AA_Redsun_CAN_Params, can_bitrate, 1000000),

    // @Param: CAN_ENABLED
    // @DisplayName: CAN Enabled
    // @Description: Enable CAN interface (0=disabled, 1=enabled)
    // @Range: 0 1
    // @User: Standard
    AP_GROUPINFO("ENABLED", 3, AA_Redsun_CAN_Params, can_enabled, 1),

    AP_GROUPEND
};

AA_Redsun_CAN_Params::AA_Redsun_CAN_Params(void) {
    AP_Param::setup_object_defaults(this, var_info);
}

// Static member initialization
AA_Redsun_CAN* AA_Redsun_CAN::_singleton = nullptr;
AA_Redsun_CAN_Params* AA_Redsun_CAN::_params = nullptr;

AA_Redsun_CAN::AA_Redsun_CAN()
{
    _singleton = this;
    if (_params == nullptr) {
        _params = new AA_Redsun_CAN_Params();
    }
    _can_iface = nullptr;
    _receive_cb = nullptr;
    _last_update_ms = 0;
    _thread_running = false;
    _can_thread_ctx = nullptr;
}

AA_Redsun_CAN::~AA_Redsun_CAN() {
    if (_singleton == this) {
        _singleton = nullptr;
    }
}

// Parse custom CAN battery data frames
// Assumed custom CAN frame format:
// CAN ID: 0x123 (example)
// Data[0-1]: Voltage（unit: 0.01 V, big-endian）
// Data[2-3]: Current（unit: 0.01 A, big-endian）
static void parse_and_send_battery_data(uint32_t can_id, const uint8_t* data, uint8_t len) {
    // Assume the custom battery data CAN ID is 0x123
    if (can_id != 0x400) {
        return;
    }
    
    if (len != 8) {
        return;
    }

    uint8_t crc = AA_Redsun_AT32Serial::crc8((uint8_t *)data, len-1);
    if (crc != data[7]) {
        return;
    }

    uint16_t type = (data[2] << 8) | data[1];
    #if AP_BATTERY_REDSUN_CAN_ENABLED
    float voltage = 0.0f;
    float current_amps = 0.0f;
    bool healthy = false;
    switch(type)
    {
        case FC_TYPE_BAT_VOLT:
        {
            uint32_t voltage_raw = (data[6] << 24) | (data[5] << 16) | (data[4] << 8) | data[3];
            voltage = voltage_raw * 0.001f;
            healthy = true;
            AP_BattMonitor_RedsunCAN::set_battery_voltage(voltage, healthy);
        }break;
        case FC_TYPE_BAT_CURRENT:
        {
            int32_t current_raw = (data[6] << 24) | (data[5] << 16) | (data[4] << 8) | data[3];
            current_amps = current_raw * 0.001f;
            if(current_amps < 0)
            {
                current_amps = -current_amps;
            }
            healthy = true;
            AP_BattMonitor_RedsunCAN::set_battery_current(current_amps, healthy);
        }break;
        case FC_TYPE_BAT_CELL1_CELL2_VOLT:
        {
            uint16_t cell1_voltage = (data[4] << 8) | data[3];
            uint16_t cell2_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_1_2(cell1_voltage, cell2_voltage);
        }break;
        case FC_TYPE_BAT_CELL3_CELL4_VOLT:
        {
            uint16_t cell3_voltage = (data[4] << 8) | data[3];
            uint16_t cell4_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_3_4(cell3_voltage, cell4_voltage);
        }break;
        case FC_TYPE_BAT_CELL5_CELL6_VOLT:
        {
            uint16_t cell5_voltage = (data[4] << 8) | data[3];
            uint16_t cell6_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_5_6(cell5_voltage, cell6_voltage);
        }break;
        case FC_TYPE_BAT_CELL7_CELL8_VOLT:
        {
            uint16_t cell7_voltage = (data[4] << 8) | data[3];
            uint16_t cell8_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_7_8(cell7_voltage, cell8_voltage);
        }break;
        case FC_TYPE_BAT_CELL9_CELL10_VOLT:
        {
            uint16_t cell9_voltage = (data[4] << 8) | data[3];
            uint16_t cell10_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_9_10(cell9_voltage, cell10_voltage);
        }break;
        case FC_TYPE_BAT_CELL11_CELL12_VOLT:
        {
            uint16_t cell11_voltage = (data[4] << 8) | data[3];
            uint16_t cell12_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_11_12(cell11_voltage, cell12_voltage);
        }break;
        case FC_TYPE_BAT_CELL13_CELL14_VOLT:
        {
            uint16_t cell13_voltage = (data[4] << 8) | data[3];
            uint16_t cell14_voltage = (data[6] << 8) | data[5];
            AP_BattMonitor_RedsunCAN::set_battery_cells_13_14(cell13_voltage, cell14_voltage);
        }break;
        case FC_TYPE_BAT_REMAIN:
        {
            uint8_t soc_pct = (data[6] << 24) | (data[5] << 16) | (data[4] << 8) | data[3];
            AP_BattMonitor_RedsunCAN::set_battery_soc(soc_pct);
        }break;
        case FC_TYPE_BAT_TEMPERATURE:
        {
            float temperature = (data[6] << 24) | (data[5] << 16) | (data[4] << 8) | data[3];
            temperature = temperature * 0.1f;
            AP_BattMonitor_RedsunCAN::set_battery_temperature(temperature);
        }break;
    }
    #endif
    // Debug information
    //GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Batt: %.2fV %.2fA", (double)voltage, (double)current_amps);
}

static void can_receive_callback(uint32_t can_id, const uint8_t* data, uint8_t len, bool is_extended) {
    // Parse and send battery data
    parse_and_send_battery_data(can_id, data, len);
}

bool AA_Redsun_CAN::init() {
    if (_params == nullptr) {
        _params = new AA_Redsun_CAN_Params();
    }

    // Check whether CAN is enabled
    if (_params->can_enabled.get() == 0) {
        return false;
    }

    // Get the CAN interface
    uint8_t iface_idx = _params->can_interface.get();
    if (iface_idx >= HAL_NUM_CAN_IFACES) {
        return false;
    }

    _can_iface = hal.can[iface_idx];
    if (_can_iface == nullptr) {
        return false;
    }

    // Check whether the interface is initialized
    if (!_can_iface->is_initialized()) {
        // If not initialized, try to initialize
        uint32_t bitrate = _params->can_bitrate.get();
        bool success = _can_iface->init(bitrate, AP_HAL::CANIface::NormalMode);
        if (!success) {
            _can_iface = nullptr;
            return false;
        }
    }

    // Create an empty thread（user code pushes data in the interrupt）
    _thread_running = true;
    _can_thread_ctx = chThdCreateStatic(
        _can_thread_wa,
        sizeof(_can_thread_wa),
        AA_CAN_THREAD_PRIORITY,
        _can_thread,
        this
    );

    if (_can_thread_ctx == nullptr) {
        _thread_running = false;
        return false;
    }

    register_receive_callback(can_receive_callback);
    return true;
}

void AA_Redsun_CAN::update() {
    // Main-loop update: receive data directly from the CAN interface
    if (!_thread_running || _can_iface == nullptr) {
        return;
    }

    // Receive CAN frames in non-blocking mode
    AP_HAL::CANFrame canframe;
    uint64_t time;
    AP_HAL::CANIface::CanIOFlags canioflag;

    const AP_HAL::CANFrame *canframe_tx = NULL;
    bool read_sel,write_sel;
    hal.can[0]->select(read_sel,write_sel,canframe_tx,0);//wait 0
    if(read_sel)
    {
        // Receive frame（non-blocking）
        if (_can_iface->receive(canframe, time, canioflag) >= 0) {

            // If a callback is registered, call it in the main loop（non-interrupt context）
            if (_receive_cb != nullptr) {
                uint32_t can_id = canframe.id;
                bool is_extended = canframe.isExtended();

                // Extract the actual CAN ID（strip flag bits）
                if (is_extended) {
                    can_id &= AP_HAL::CANFrame::MaskExtID;
                } else {
                    can_id &= AP_HAL::CANFrame::MaskStdID;
                }

                // Call the user callback in the main loop（safe）
                _receive_cb(can_id, canframe.data, canframe.dlc, is_extended);
            }
        }
    }
}

// Thread function - process CAN updates in a separate thread
THD_FUNCTION(AA_Redsun_CAN::_can_thread, arg) {
    // Convert the parameter to an object pointer
    AA_Redsun_CAN* can = reinterpret_cast<AA_Redsun_CAN*>(arg);
    if (can == nullptr) {
        return; // Invalid parameter, exit the thread
    }

    // Set the thread name（for easier debugging）
    chRegSetThreadName("AA_Redsun_CAN");

    // Thread main loop
    while (true) {
        // Call the object update method to process CAN frames
        can->update();
        
        // Delay briefly to yield CPU to other threads
        chThdSleepMicroseconds(5000); // 5ms
        // uint8_t data[8];
        // uint16_t type = FC_TYPE_CMD;
        // uint32_t data32 = FC_CMD_HEARTBEAT;
        // data[0] = CMD_FLIGHT_CTRL_ID;
        // data[1] = type & 0x00ff;
        // data[2] = type >> 8;
        // data[3] = data32 & 0x00ff;
        // data[4] = data32 >> 8;
        // data[5] = data32 >> 16;
        // data[6] = data32 >> 24;
        // data[7] = AA_Redsun_AT32Serial::crc8(data, 7);
        // can->send_frame_std(CAN_FLIGHT_CTRL_HEARTBEAT_ADDR, data, 8);
    }
}

int16_t AA_Redsun_CAN::send_frame_std(uint32_t can_id, const uint8_t* data, uint8_t len) {
    if (_can_iface == nullptr) {
        return -1;
    }

    // Limit data length
    if (len > 8) {
        len = 8;
    }

    // Create standard frame（11-bit ID）
    AP_HAL::CANFrame frame(can_id & AP_HAL::CANFrame::MaskStdID, data, len);

    return _can_iface->send(frame, AP_HAL::micros64() + 100000, 0);
}

int16_t AA_Redsun_CAN::send_frame_ext(uint32_t can_id, const uint8_t* data, uint8_t len) {
    if (_can_iface == nullptr) {
        return -1;
    }

    // Limit data length
    if (len > 8) {
        len = 8;
    }

    // Create extended frame（29-bit ID）
    uint32_t ext_id = (can_id & AP_HAL::CANFrame::MaskExtID) | AP_HAL::CANFrame::FlagEFF;
    AP_HAL::CANFrame frame(ext_id, data, len);

    return _can_iface->send(frame, AP_HAL::micros64() + 100000, 0);
}

int16_t AA_Redsun_CAN::send_frame(const AP_HAL::CANFrame& frame) {
    if (_can_iface == nullptr) {
        return -1;
    }

    return _can_iface->send(frame, AP_HAL::micros64() + 100000, 0);
}

void AA_Redsun_CAN::register_receive_callback(ReceiveCallback cb) {
    _receive_cb = cb;
}