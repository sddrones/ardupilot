// d:\test\MyFlight\ardupilot20240710\libraries\AP_BattMonitor\AP_BattMonitor_RedsunCAN.cpp
#include "AP_BattMonitor_RedsunCAN.h"

#if AP_BATTERY_REDSUN_CAN_ENABLED

// Static member variable initialization
float AP_BattMonitor_RedsunCAN::_voltage = 0.0f;
float AP_BattMonitor_RedsunCAN::_current_amps = 0.0f;
bool AP_BattMonitor_RedsunCAN::_healthy = false;
uint32_t AP_BattMonitor_RedsunCAN::_last_update_ms = 0;
const uint32_t AP_BattMonitor_RedsunCAN::_timeout_ms = 5000;  // 5 second timeout

AP_BattMonitor_RedsunCAN::AP_BattMonitor_RedsunCAN(AP_BattMonitor &mon, AP_BattMonitor::BattMonitor_State &mon_state, AP_BattMonitor_Params &params)
    : AP_BattMonitor_Backend(mon, mon_state, params)
{
}

void AP_BattMonitor_RedsunCAN::init()
{
    // Initialization complete
}

void AP_BattMonitor_RedsunCAN::read()
{
    // Check data timeout
    if ((AP_HAL::millis() - _last_update_ms) > _timeout_ms) {
        _state.healthy = false;
        return;
    }

    // Update battery state
    _state.voltage = _voltage;
    _state.current_amps = _current_amps;
    _state.healthy = _healthy;
    _state.last_time_micros = AP_HAL::micros();
}

// Static interface: set battery data（called by the external CAN module）
void AP_BattMonitor_RedsunCAN::set_battery_data(float voltage, float current_amps, bool healthy)
{
    _voltage = voltage;
    _current_amps = current_amps;
    _healthy = healthy;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_voltage(float voltage, bool healthy)
{
    _voltage = voltage;
    _healthy = healthy;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_current(float current_amps, bool healthy)
{
    _current_amps = current_amps;
    _healthy = healthy;
    _last_update_ms = AP_HAL::millis();
}

#endif // AP_BATTERY_REDSUN_CAN_ENABLED
