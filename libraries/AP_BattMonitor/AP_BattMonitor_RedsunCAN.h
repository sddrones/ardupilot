// d:\test\MyFlight\ardupilot20240710\libraries\AP_BattMonitor\AP_BattMonitor_RedsunCAN.h
#pragma once

#include "AP_BattMonitor_Backend.h"

#if AP_BATTERY_REDSUN_CAN_ENABLED

class AP_BattMonitor_RedsunCAN : public AP_BattMonitor_Backend
{
public:
    // Constructor
    AP_BattMonitor_RedsunCAN(AP_BattMonitor &mon, AP_BattMonitor::BattMonitor_State &mon_state, AP_BattMonitor_Params &params);

    // Initialize
    virtual void init() override;

    // Read battery data（called by the flight controller main loop at 10 Hz）
    virtual void read() override;

    // Return whether current data is provided
    virtual bool has_current() const override { return true; }

    // Return whether consumed energy data is provided
    virtual bool has_consumed_energy() const override { return true; }
    
    // Return whether cell voltage data is provided（must return true before the flight controller reads cell_voltages）
    virtual bool has_cell_voltages() const override { return true; }

    // Return whether temperature data is provided
    virtual bool has_temperature() const override { return _temperature >= -273.0f; }

    // Return remaining battery percentage
    virtual bool capacity_remaining_pct(uint8_t &percentage) const override;

    // Static interface: set battery data（called by the external CAN module）
    static void set_battery_data(float voltage, float current_amps, bool healthy);
    static void set_battery_voltage(float voltage, bool healthy);
    static void set_battery_current(float current_amps, bool healthy);
    static void set_battery_cells_1_2(uint16_t cell1, uint16_t cell2);
    static void set_battery_cells_3_4(uint16_t cell3, uint16_t cell4);
    static void set_battery_cells_5_6(uint16_t cell5, uint16_t cell6);
    static void set_battery_cells_7_8(uint16_t cell7, uint16_t cell8);
    static void set_battery_cells_9_10(uint16_t cell9, uint16_t cell10);
    static void set_battery_cells_11_12(uint16_t cell11, uint16_t cell12);
    static void set_battery_cells_13_14(uint16_t cell13, uint16_t cell14);
    // Set remaining battery percentage（0-100）
    static void set_battery_soc(uint8_t soc_pct);
    // Set battery temperature
    static void set_battery_temperature(float temperature);

private:
    // Static member variables store battery data
    static float _voltage;              // Voltage（volts）
    static float _current_amps;         // Current（amps）
    static bool _healthy;               // Whether healthy
    static uint32_t _last_update_ms;    // Last update time
    static const uint32_t _timeout_ms;  // Timeout（5translated）
    static uint16_t _cells[AP_BATT_MONITOR_CELLS_MAX]; // Cell voltage（millivolts）
    static uint8_t _soc_pct;            // Remaining battery percentage（0-100）
    static float _temperature;          // Temperature in degrees Celsius
};

#endif // AP_BATTERY_REDSUN_CAN_ENABLED