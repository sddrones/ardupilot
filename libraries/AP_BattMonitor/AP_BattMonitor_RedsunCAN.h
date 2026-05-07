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

    // Static interface: set battery data（called by the external CAN module）
    static void set_battery_data(float voltage, float current_amps, bool healthy);
    static void set_battery_voltage(float voltage, bool healthy);
    static void set_battery_current(float current_amps, bool healthy);

private:
    // Static member variables store battery data
    static float _voltage;              // Voltage（volts）
    static float _current_amps;         // Current（amps）
    static bool _healthy;               // Whether healthy
    static uint32_t _last_update_ms;    // Last update time
    static const uint32_t _timeout_ms;  // Timeout（5translated）
};

#endif // AP_BATTERY_REDSUN_CAN_ENABLED
