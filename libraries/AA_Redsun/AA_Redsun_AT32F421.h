#pragma once

#include <RC_Channel/RC_Channel.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>

#include <AP_HAL/Semaphores.h>

#ifndef HAL_REDSUN_AT32F421_I2C_ADDR
 #define HAL_REDSUN_AT32F421_I2C_ADDR  (0x77)
#endif

#define AT32F421_DEFAULT_CHIP_ID               (0x58)
#define AT32F421_ADC_C_REG_L                   (0X00)
#define AT32F421_ADC_C_REG_H                   (0X01)
#define AT32F421_ADC_V_REG_L                   (0X02)
#define AT32F421_ADC_V_REG_H                   (0X03)
#define AT32F421_ADC_T_REG_L                   (0X04)
#define AT32F421_ADC_T_REG_H                   (0X05)
#define AT32F421_CHIP_ID_REG                   (0x06)
#define AT32F421_VIDEO_SWITCH_REG              (0X07)
#define AT32F421_VIDEO_ON_OFF_REG              (0X08)
#define AT32F421_CRC8_REG                      (0X09)

class AA_Redsun_AT32F421
{
public:
    AA_Redsun_AT32F421();
    AA_Redsun_AT32F421(AP_HAL::OwnPtr<AP_HAL::Device> dev);
    void init();
    uint16_t get_current_adc();
    uint16_t get_volt_adc();
    static AA_Redsun_AT32F421 * probe(AP_HAL::OwnPtr<AP_HAL::Device> dev);
    bool write_register(uint8_t reg, uint8_t value, bool send_stop = true);

private:

    bool _init(void);
    void _timer(void);
    void _update_temperature(int32_t);
    void _update_pressure(int32_t);

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    //AA_Redsun_AT32F421 *sensor;
    bool _has_sample;
    uint8_t _instance;
    int32_t _t_fine;

    uint16_t current_adc;
    uint16_t volt_adc;
    uint16_t temperature_adc;
};
