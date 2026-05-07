// d:\test\MyFlight\ardupilot20240710\libraries\AP_BattMonitor\AP_BattMonitor_RedsunCAN.cpp
#include "AP_BattMonitor_RedsunCAN.h"

#if AP_BATTERY_REDSUN_CAN_ENABLED

// Static member variable initialization
float AP_BattMonitor_RedsunCAN::_voltage = 0.0f;
float AP_BattMonitor_RedsunCAN::_current_amps = 0.0f;
bool AP_BattMonitor_RedsunCAN::_healthy = false;
uint32_t AP_BattMonitor_RedsunCAN::_last_update_ms = 0;
const uint32_t AP_BattMonitor_RedsunCAN::_timeout_ms = 5000;  // 5 second timeout
uint16_t AP_BattMonitor_RedsunCAN::_cells[AP_BATT_MONITOR_CELLS_MAX] = {0};
uint8_t AP_BattMonitor_RedsunCAN::_soc_pct = 0;  // Remaining battery percentage
float AP_BattMonitor_RedsunCAN::_temperature = -273.0f;  // Temperature in degrees Celsius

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
    for(int i=0; i<AP_BATT_MONITOR_CELLS_MAX; i++)
    {
        _state.cell_voltages.cells[i] = _cells[i];
    }
    // Update temperature（if valid）
    if (_temperature >= -273.0f) {
        _state.temperature = _temperature;
    }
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

void AP_BattMonitor_RedsunCAN::set_battery_cells_1_2(uint16_t cell1, uint16_t cell2)
{
    _cells[0] = cell1;
    _cells[1] = cell2;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_3_4(uint16_t cell3, uint16_t cell4)
{
    _cells[2] = cell3;
    _cells[3] = cell4;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_5_6(uint16_t cell5, uint16_t cell6)
{
    _cells[4] = cell5;
    _cells[5] = cell6;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_7_8(uint16_t cell7, uint16_t cell8)
{
    _cells[6] = cell7;
    _cells[7] = cell8;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_9_10(uint16_t cell9, uint16_t cell10)
{
    _cells[8] = cell9;
    _cells[9] = cell10;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_11_12(uint16_t cell11, uint16_t cell12)
{
    _cells[10] = cell11;
    _cells[11] = cell12;
    _last_update_ms = AP_HAL::millis();
}

void AP_BattMonitor_RedsunCAN::set_battery_cells_13_14(uint16_t cell13, uint16_t cell14)
{
    _cells[12] = cell13;
    _cells[13] = cell14;
    _last_update_ms = AP_HAL::millis();
}

// Set remaining battery percentage
void AP_BattMonitor_RedsunCAN::set_battery_soc(uint8_t soc_pct)
{
    _soc_pct = soc_pct;
    _last_update_ms = AP_HAL::millis();
}

// Set battery temperature
void AP_BattMonitor_RedsunCAN::set_battery_temperature(float temperature)
{
    _temperature = temperature;
    _last_update_ms = AP_HAL::millis();
}

// Return remaining battery percentage
bool AP_BattMonitor_RedsunCAN::capacity_remaining_pct(uint8_t &percentage) const
{
    if (!_healthy || (AP_HAL::millis() - _last_update_ms) > _timeout_ms) {
        return false;
    }
    percentage = _soc_pct;
    return true;
}

#endif // AP_BATTERY_REDSUN_CAN_ENABLED
