#pragma once

#include <RC_Channel/RC_Channel.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>

#include <AP_HAL/Semaphores.h>

#ifndef HAL_FLYTOUAV_AT32F421_I2C_ADDR
 #define HAL_FLYTOUAV_AT32F421_I2C_ADDR  (0x77)
#endif

class AA_Flytouav_AT32F421
{
public:
    AA_Flytouav_AT32F421();
    AA_Flytouav_AT32F421(AP_HAL::OwnPtr<AP_HAL::Device> dev);
    void init();
    uint16_t get_current_adc();
    uint16_t get_volt_adc();
    static AA_Flytouav_AT32F421 * probe(AP_HAL::OwnPtr<AP_HAL::Device> dev);

private:

    bool _init(void);
    void _timer(void);
    void _update_temperature(int32_t);
    void _update_pressure(int32_t);

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    //AA_Flytouav_AT32F421 *sensor;
    bool _has_sample;
    uint8_t _instance;
    int32_t _t_fine;

    uint16_t current_adc;
    uint16_t volt_adc;
    uint16_t temperature_adc;
};
