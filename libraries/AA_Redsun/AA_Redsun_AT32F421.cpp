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
#include "AA_Redsun_AT32F421.h"
#include <AP_HAL/AP_HAL.h>
#include <Filter/Filter.h>

#include <utility>
#include <stdio.h>

#include <AP_HAL/I2CDevice.h>
#include <GCS_MAVLink/GCS.h>

#include <utility>
#include <queue>
#include <AP_HAL_ChibiOS/hwdef/common/flash.h>

#define REGIST_CODE_SIZE			 (12)
#define REGIST_ADDR			 (0x08008000-16)

enum REG_TYPE{
	REG_TYPE_GETID = 0,
	REG_TYPE_ID,
    REG_TYPE_REGIST_ERROR = 253,
	REG_TYPE_REGIST = 254,
	REG_TYPE_REGIST_ACK = 255
};

REG_PACK reg_pack;
extern const AP_HAL::HAL &hal;
//static const AP_HAL::HAL& hal = AP_HAL::get_HAL();

AA_Redsun_AT32F421::AA_Redsun_AT32F421()
{
}

uint8_t AA_Redsun_AT32F421::crc8(uint8_t *data, uint32_t length)
{
    /******************************************************************************
 * Name:    CRC-8               x8+x2+x+1
 * Poly:    0x07
 * Init:    0x00
 * Refin:   False
 * Refout:  False
 * Xorout:  0x00
 * Note:
 *****************************************************************************/
    uint8_t i;
    uint8_t crc = 0;        // Initial value
    while (length--) {
        crc ^= *data++;        // crc ^= *data; data++;
        for (i = 0; i < 8; i++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }
    return crc;
}

AA_Redsun_AT32F421::AA_Redsun_AT32F421(AP_HAL::OwnPtr<AP_HAL::Device> dev)
    : _dev(std::move(dev))
{
    current_adc = 1000;
    volt_adc = 1000;
    temperature_adc = 1000;
}

AA_Redsun_AT32F421 *AA_Redsun_AT32F421::probe(AP_HAL::OwnPtr<AP_HAL::Device> dev)
{
    if (!dev) {
        return nullptr;
    }
    //GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AT32F421::probe");
    AA_Redsun_AT32F421 *sensor = new AA_Redsun_AT32F421(std::move(dev));
    if (!sensor || !sensor->_init()) {
        delete sensor;
        return nullptr;
    }
    
    return sensor;
}

void AA_Redsun_AT32F421::init()
{
    probe(std::move(hal.i2c_mgr->get_device(HAL_REDSUN_AT32F421_BUS, HAL_REDSUN_AT32F421_I2C_ADDR)));
}

uint16_t AA_Redsun_AT32F421::get_current_adc()
{
    if (!_dev) {
        return current_adc;
    }
    uint8_t buf[2];
    WITH_SEMAPHORE(_dev->get_semaphore());
    if(_dev->read_registers(AT32F421_ADC_C_REG_L, buf, sizeof(buf)))
    {
        //current_adc = *(uint16_t*)buf;
        memcpy(&current_adc, buf, sizeof(uint16_t));
    }
    return current_adc;
}

uint16_t AA_Redsun_AT32F421::get_volt_adc()
{
    if (!_dev) {
        return volt_adc;
    }
    uint8_t buf[2];
    WITH_SEMAPHORE(_dev->get_semaphore());
    if(_dev->read_registers(AT32F421_ADC_V_REG_L, buf, sizeof(buf)))
    {
        //volt_adc = *(uint16_t*)buf;
        memcpy(&volt_adc, buf, sizeof(uint16_t));
    }
    return volt_adc;
}

bool AA_Redsun_AT32F421::write_register(uint8_t reg, uint8_t value, bool send_stop)
{
    if (!_dev) {
        return false;
    }
    WITH_SEMAPHORE(_dev->get_semaphore());
    return _dev->write_register(reg, value, send_stop);
}

bool AA_Redsun_AT32F421::_init()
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

    // Create the MAVLink command handling thread
    hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AA_Redsun_AT32F421::_mavlink_command_thread, void), 
                               "mavlink_command", 
                               2048, 
                               AP_HAL::Scheduler::PRIORITY_IO, 
                               0);

    return true;
}

const mavlink_channel_t mavlink_comm_tab[4] = {
    MAVLINK_COMM_0,
    MAVLINK_COMM_1,
    MAVLINK_COMM_2,
    MAVLINK_COMM_3,
};

int AA_Redsun_AT32F421::send_command_long(mavlink_command_long_t *cmd)
{
    uint8_t channels[3];
    channels[0] = gcs().get_channel_from_port_number(0);//USB MAVLink channel
    channels[1] = gcs().get_channel_from_port_number(3);//telemetry MAVLink channel
    channels[2] = gcs().get_channel_from_port_number(1);//AI MAVLink channel
    for(int i=0;i<sizeof(channels);i++)
    {   
        if(channels[i] != UINT8_MAX)
        {
            // Send MAVLink to USB and telemetry
            mavlink_channel_t mavlink_chan = mavlink_comm_tab[channels[i]];
            // Send MAVLink message
            mavlink_msg_command_long_send(
                mavlink_chan, 
                cmd->target_system, // target system ID
                cmd->target_component, // target component ID
                cmd->command, // command ID
                cmd->confirmation, // confirmation count
                cmd->param1, // parameter 1
                cmd->param2, // parameter 2
                cmd->param3, // parameter 3
                cmd->param4, // parameter 4
                cmd->param5, // parameter 5
                cmd->param6, // parameter 6B
                cmd->param7 // parameter 7
            );
        }
    }
    return 0;
}

int AA_Redsun_AT32F421::send_reg_pack(REG_PACK *pack,uint16_t command) {
    mavlink_command_long_t command_long;
    command_long.target_system = 0;//REG_SYSID; // target ID
    command_long.target_component = 2; // component ID

    command_long.command = command; 

    command_long.confirmation = 0; //confirmation count
    memcpy(&command_long.param1,pack,sizeof(REG_PACK));

    send_command_long(&command_long);
    return 0;
}

int8_t AA_Redsun_AT32F421::regist_decode(mavlink_command_long_t *cmd)
{
	if(cmd->command == MAV_CMD_USER_1)
	{
        uint8_t cur_sysid = 0;
        enum ap_var_type param_type;
        uint16_t param_flags;
        AP_Param* sysid = AP_Param::find("SYSID_THISMAV", &param_type, &param_flags);
        if (sysid != nullptr && param_type == AP_PARAM_INT16)
        {
            //vtxex_en->set_and_save_by_name_ifchanged("VTXEX_en", 0);
            AP_Int16* int16_param = static_cast<AP_Int16*>(sysid);
            cur_sysid = int16_param->get();
        }else{
            return -1;
        }
		if(cmd->target_system == cur_sysid)
		{
			REG_PACK *preg = (REG_PACK*)&cmd->param1;
			if(preg->type == REG_TYPE_GETID)
			{
                uint8_t len = MAVLINK_MSG_AUTOPILOT_VERSION_FIELD_UID2_LEN;
                hal.util->get_system_id_unformatted(reg_pack.id, len);
				reg_pack.type = REG_TYPE_ID;
				send_reg_pack(&reg_pack,MAV_CMD_USER_1);
				return 0;
			}else if(preg->type == REG_TYPE_REGIST)
			{
                uint32_t *pregist = (uint32_t *)REGIST_ADDR;
                uint32_t reg_id[3];
                memcpy(reg_id, preg->id, sizeof(reg_id));
                if(pregist[0] == 0xFFFFFFFF && pregist[1] == 0xFFFFFFFF && pregist[2] == 0xFFFFFFFF)
                {
                    reg_pack.type = REG_TYPE_REGIST_ACK;
		            stm32_flash_write(REGIST_ADDR, preg->id, 12);
                }else if(pregist[0] == reg_id[0] && pregist[1] == reg_id[1] && pregist[2] == reg_id[2])
                {
                    reg_pack.type = REG_TYPE_REGIST_ACK;
                }
                else{
                    reg_pack.type = REG_TYPE_REGIST_ERROR;
                }
				send_reg_pack(&reg_pack,MAV_CMD_USER_1);
				return 0;
			}
		}
	}
	return -1;
}

int AA_Redsun_AT32F421::at32_command_long(mavlink_command_long_t *cmd)
{
    if(cmd->command == MAV_CMD_USER_2)
    {
        uint8_t crc = crc8((uint8_t *)cmd, sizeof(mavlink_command_long_t));
        {
            WITH_SEMAPHORE(_dev->get_semaphore());
            // Build the transmit buffer with register address and data
            uint8_t send_buf[1 + sizeof(mavlink_command_long_t)];
            send_buf[0] = AT32F421_PACK_START;
            memcpy(&send_buf[1], (uint8_t *)cmd, sizeof(mavlink_command_long_t));
            // Send data with the transfer method
            _dev->transfer(send_buf, sizeof(send_buf), nullptr, 0);
            _dev->write_register(AT32F421_CRC8_REG, crc, true);
            _dev->write_register(AT32F421_SYNC, 1, true);
        }
        
        uint8_t sync = 0;
        do{
            hal.scheduler->delay(20);
            {
                WITH_SEMAPHORE(_dev->get_semaphore());
                _dev->read_registers(AT32F421_SYNC,&sync,1);
            }
        }
        while(sync == 0x01);
        if(sync == 2)
        {
            {
                WITH_SEMAPHORE(_dev->get_semaphore());
                _dev->read_registers(AT32F421_PACK_START,(uint8_t *)cmd,sizeof(REG_PACK));
                _dev->read_registers(AT32F421_CRC8_REG,&crc,1);
            }
            if(crc == crc8((uint8_t *)cmd, sizeof(mavlink_command_long_t)))
            {
                cmd->command = MAV_CMD_USER_2;
                send_command_long(cmd);
            }
        }
        return 0;
    }
    return -1;
}

extern std::queue<mavlink_command_long_t> command_long_queue_all;
// MAVLink command handling thread
void AA_Redsun_AT32F421::_mavlink_command_thread(void)
{
    static uint16_t old_rc6 = 0;
    
    while (true) {
        // Check hal.rcin->read(6)
        if (hal.rcin) {
            uint16_t rc6_value = hal.rcin->read(6);
            if (rc6_value != old_rc6) {
                old_rc6 = rc6_value;
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RC6 changed: %d", rc6_value);

                // Safe I2C write operation
                if (_dev) {
                    uint8_t video_sw = 0;
                    if (rc6_value >= 1600) {
                        video_sw = 2;
                    } else if (rc6_value <= 1400) {
                        video_sw = 0;
                    } else {
                        video_sw = 1;
                    }
                    
                    WITH_SEMAPHORE(_dev->get_semaphore());
                    _dev->write_register(AT32F421_VIDEO_SWITCH_REG, video_sw, true);
                }
            }
        }
        
        // Process MAVLink command packets
        // MAVLink command handling logic can be added here
        // For example, listen for specific MAVLink messages and run the corresponding action
        if (!command_long_queue_all.empty()) {
            mavlink_command_long_t command = command_long_queue_all.front();
            command_long_queue_all.pop();
            // Handle COMMAND_LONG messages
            regist_decode(&command);
            at32_command_long(&command);
        }
        
        // Sleep the thread to avoid excessive CPU usage
        hal.scheduler->delay(20);
    }
}