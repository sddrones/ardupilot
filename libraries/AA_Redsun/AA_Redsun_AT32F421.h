#pragma once

#include <RC_Channel/RC_Channel.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>

#include <AP_HAL/Semaphores.h>
#include <GCS_MAVLink/GCS.h>

#ifndef HAL_REDSUN_AT32F421_I2C_ADDR
 #define HAL_REDSUN_AT32F421_I2C_ADDR  (0x77)
#endif

#define AT32F421_DEFAULT_CHIP_ID               (0x58)

enum REG_ADDR{
	AT32F421_ADC_C_REG_L = 0,
	AT32F421_ADC_C_REG_H,
	AT32F421_ADC_V_REG_L,
	AT32F421_ADC_V_REG_H,
	AT32F421_ADC_T_REG_L,
	AT32F421_ADC_T_REG_H,
	AT32F421_CHIP_ID_REG,
	AT32F421_VIDEO_SWITCH_REG,
	AT32F421_VIDEO_ON_OFF_REG,
	AT32F421_CRC8_REG,
	AT32F421_PACK_START = 10,
	AT32F421_PACK_END = AT32F421_PACK_START + 36,
	AT32F421_SYNC,
};

// Save the current packing rule and set the new packing rule to 1 byte
#pragma pack(push, 1)
typedef struct { // total size must be 28 bytes
    uint16_t type;      // 2bytes
    uint8_t reserve[2]; // 2bytes
    uint32_t random_data; // 4bytes
    uint8_t id[20];     // 20bytes
    // 2+2+4+20 = 28bytes，meets the requirement
} REG_PACK;
// Immediately restore the previously saved default packing rule
#pragma pack(pop)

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
    void _mavlink_command_thread(void);
    int8_t regist_decode(mavlink_command_long_t *cmd);
    int send_reg_pack(REG_PACK *pack,uint16_t command);
    uint8_t crc8(uint8_t *data, uint32_t length);
    int send_command_long(mavlink_command_long_t *cmd);
    int at32_command_long(mavlink_command_long_t *cmd);
    uint32_t crc32_calculate(const uint8_t *data, uint32_t len);

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    //AA_Redsun_AT32F421 *sensor;
    bool _has_sample;
    uint8_t _instance;
    int32_t _t_fine;

    uint16_t current_adc;
    uint16_t volt_adc;
    uint16_t temperature_adc;
};