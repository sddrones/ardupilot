/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "AA_Flytouav_AT32F421.h"
#include <AP_HAL/AP_HAL.h>
#include <Filter/Filter.h>

#include <utility>
#include <stdio.h>

#include <AP_HAL/I2CDevice.h>
#include <GCS_MAVLink/GCS.h>

#include <utility>

extern const AP_HAL::HAL &hal;
//static const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#define AT32F421_DEFAULT_CHIP_ID               (0x58)
#define AT32F421_ADC_C_REG_L                   (0X00)
#define AT32F421_ADC_C_REG_H                   (0X01)
#define AT32F421_ADC_V_REG_L                   (0X02)
#define AT32F421_ADC_V_REG_H                   (0X03)
#define AT32F421_ADC_T_REG_L                   (0X04)
#define AT32F421_ADC_T_REG_H                   (0X05)
#define AT32F421_CHIP_ID_REG                   (0x06)  /* Chip ID Register */
#define AT32F421_VIDEO_SWITCH_REG              (0X07)
#define AT32F421_CRC8_REG                      (0X08)

AA_Flytouav_AT32F421::AA_Flytouav_AT32F421()
{
}

AA_Flytouav_AT32F421::AA_Flytouav_AT32F421(AP_HAL::OwnPtr<AP_HAL::Device> dev)
    : _dev(std::move(dev))
{
    current_adc = 1000;
    volt_adc = 1000;
    temperature_adc = 1000;
}

AA_Flytouav_AT32F421 *AA_Flytouav_AT32F421::probe(AP_HAL::OwnPtr<AP_HAL::Device> dev)
{
    if (!dev) {
        return nullptr;
    }
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Flytouav_AT32F421::probe");
    AA_Flytouav_AT32F421 *sensor = new AA_Flytouav_AT32F421(std::move(dev));
    if (!sensor || !sensor->_init()) {
        delete sensor;
        return nullptr;
    }
    
    return sensor;
}

void AA_Flytouav_AT32F421::init()
{
    probe(std::move(hal.i2c_mgr->get_device(HAL_FLYTOUAV_AT32F421_BUS, HAL_FLYTOUAV_AT32F421_I2C_ADDR)));
}

uint16_t AA_Flytouav_AT32F421::get_current_adc()
{
    uint8_t buf[2];
    WITH_SEMAPHORE(_dev->get_semaphore());
    if(_dev->read_registers(AT32F421_ADC_C_REG_L, buf, sizeof(buf)))
    {
        //current_adc = *(uint16_t*)buf;
        memcpy(&current_adc, buf, sizeof(uint16_t));
    }
    return current_adc;
}

uint16_t AA_Flytouav_AT32F421::get_volt_adc()
{
    uint8_t buf[2];
    WITH_SEMAPHORE(_dev->get_semaphore());
    if(_dev->read_registers(AT32F421_ADC_V_REG_L, buf, sizeof(buf)))
    {
        //volt_adc = *(uint16_t*)buf;
        memcpy(&volt_adc, buf, sizeof(uint16_t));
    }
    return volt_adc;
}

bool AA_Flytouav_AT32F421::_init()
{
    if (!_dev) {
        return false;
    }
    WITH_SEMAPHORE(_dev->get_semaphore());

    _has_sample = false;

    _dev->set_speed(AP_HAL::Device::SPEED_HIGH);

    uint8_t whoami;
    if (!_dev->read_registers(AT32F421_CHIP_ID_REG, &whoami, 1)  ||
        whoami != AT32F421_DEFAULT_CHIP_ID) {
        // not a AT32F421
        //return false;
    }

    //_dev->setup_checked_registers(2, 20);

    // request 50Hz update
    _dev->register_periodic_callback(20 * AP_USEC_PER_MSEC, FUNCTOR_BIND_MEMBER(&AA_Flytouav_AT32F421::_timer, void));

    return true;
}

//  acumulate a new sensor reading
void AA_Flytouav_AT32F421::_timer(void)
{
    static uint8_t video_sw = 0;
    static uint16_t old_rc7 = 0;
    // _dev->read_registers(AT32F421_REG_DATA, buf, sizeof(buf));

    // _update_temperature((buf[3] << 12) | (buf[4] << 4) | (buf[5] >> 4));
    // _update_pressure((buf[0] << 12) | (buf[1] << 4) | (buf[2] >> 4));

    // _dev->check_next_register();

    //  uint8_t buf[6];
    // if(_dev->read_registers(AT32F421_ADC_C_REG_L, buf, sizeof(buf)))
    // {
    //     current_adc = *(uint16_t*)buf;
    //     volt_adc = *(uint16_t*)(buf[2]);
    //     temperature_adc = *(uint16_t*)(buf[4]);
    // }
    //WITH_SEMAPHORE(_dev->get_semaphore());
    //GCS_SEND_TEXT(MAV_SEVERITY_INFO, "\nAT32F421 write i2c:%d\n",crc);
    if(hal.rcin->read(6) != old_rc7)
    {
        old_rc7 = hal.rcin->read(6);
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "\nAT32F421 RC7=%d\n",old_rc7);
        if(old_rc7 >= 1600)
        {
            video_sw = 2;
        }else if(old_rc7 <= 1400)
        {
            video_sw = 0;
        }else
        {
            video_sw = 1;
        }
        _dev->write_register(AT32F421_VIDEO_SWITCH_REG,video_sw, true);
    }
}
