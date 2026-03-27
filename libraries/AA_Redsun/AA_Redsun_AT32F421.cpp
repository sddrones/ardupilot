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
    //2...7reserved
    //246...252reserved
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

// Full CRC32 table
static const uint32_t crc32_table[256] = {
    0x00000000, 0x77073096, 0xEE0E612C, 0x990951BA,
    0x076DC419, 0x706AF48F, 0xE963A535, 0x9E6495A3,
    0x0EDB8832, 0x79DCB8A4, 0xE0D5E91E, 0x97D2D988,
    0x09B64C2B, 0x7EB17CBD, 0xE7B82D07, 0x90BF1D91,
    0x1DB71064, 0x6AB020F2, 0xF3B97148, 0x84BE41DE,
    0x1ADAD47D, 0x6DDDE4EB, 0xF4D4B551, 0x83D385C7,
    0x136C9856, 0x646BA8C0, 0xFD62F97A, 0x8A65C9EC,
    0x14015C4F, 0x63066CD9, 0xFA0F3D63, 0x8D080DF5,
    0x3B6E20C8, 0x4C69105E, 0xD56041E4, 0xA2677172,
    0x3C03E4D1, 0x4B04D447, 0xD20D85FD, 0xA50AB56B,
    0x35B5A8FA, 0x42B2986C, 0xDBBBC9D6, 0xACBCF940,
    0x32D86CE3, 0x45DF5C75, 0xDCD60DCF, 0xABD13D59,
    0x26D930AC, 0x51DE003A, 0xC8D75180, 0xBFD06116,
    0x21B4F4B5, 0x56B3C423, 0xCFBA9599, 0xB8BDA50F,
    0x2802B89E, 0x5F058808, 0xC60CD9B2, 0xB10BE924,
    0x2F6F7C87, 0x58684C11, 0xC1611DAB, 0xB6662D3D,
    0x76DC4190, 0x01DB7106, 0x98D220BC, 0xEFD5102A,
    0x71B18589, 0x06B6B51F, 0x9FBFE4A5, 0xE8B8D433,
    0x7807C9A2, 0x0F00F934, 0x9609A88E, 0xE10E9818,
    0x7F6A0DBB, 0x086D3D2D, 0x91646C97, 0xE6635C01,
    0x6B6B51F4, 0x1C6C6162, 0x856530D8, 0xF262004E,
    0x6C0695ED, 0x1B01A57B, 0x8208F4C1, 0xF50FC457,
    0x65B0D9C6, 0x12B7E950, 0x8BBEB8EA, 0xFCB9887C,
    0x62DD1DDF, 0x15DA2D49, 0x8CD37CF3, 0xFBD44C65,
    0x4DB26158, 0x3AB551CE, 0xA3BC0074, 0xD4BB30E2,
    0x4ADFA541, 0x3DD895D7, 0xA4D1C46D, 0xD3D6F4FB,
    0x4369E96A, 0x346ED9FC, 0xAD678846, 0xDA60B8D0,
    0x44042D73, 0x33031DE5, 0xAA0A4C5F, 0xDD0D7CC9,
    0x5005713C, 0x270241AA, 0xBE0B1010, 0xC90C2086,
    0x5768B525, 0x206F85B3, 0xB966D409, 0xCE61E49F,
    0x5EDEF90E, 0x29D9C998, 0xB0D09822, 0xC7D7A8B4,
    0x59B33D17, 0x2EB40D81, 0xB7BD5C3B, 0xC0BA6CAD,
    0xEDB88320, 0x9ABFB3B6, 0x03B6E20C, 0x74B1D29A,
    0xEAD54739, 0x9DD277AF, 0x04DB2615, 0x73DC1683,
    0xE3630B12, 0x94643B84, 0x0D6D6A3E, 0x7A6A5AA8,
    0xE40ECF0B, 0x9309FF9D, 0x0A00AE27, 0x7D079EB1,
    0xF00F9344, 0x8708A3D2, 0x1E01F268, 0x6906C2FE,
    0xF762575D, 0x806567CB, 0x196C3671, 0x6E6B06E7,
    0xFED41B76, 0x89D32BE0, 0x10DA7A5A, 0x67DD4ACC,
    0xF9B9DF6F, 0x8EBEEFF9, 0x17B7BE43, 0x60B08ED5,
    0xD6D6A3E8, 0xA1D1937E, 0x38D8C2C4, 0x4FDFF252,
    0xD1BB67F1, 0xA6BC5767, 0x3FB506DD, 0x48B2364B,
    0xD80D2BDA, 0xAF0A1B4C, 0x36034AF6, 0x41047A60,
    0xDF60EFC3, 0xA867DF55, 0x316E8EEF, 0x4669BE79,
    0xCB61B38C, 0xBC66831A, 0x256FD2A0, 0x5268E236,
    0xCC0C7795, 0xBB0B4703, 0x220216B9, 0x5505262F,
    0xC5BA3BBE, 0xB2BD0B28, 0x2BB45A92, 0x5CB36A04,
    0xC2D7FFA7, 0xB5D0CF31, 0x2CD99E8B, 0x5BDEAE1D,
    0x9B64C2B0, 0xEC63F226, 0x756AA39C, 0x026D930A,
    0x9C0906A9, 0xEB0E363F, 0x72076785, 0x05005713,
    0x95BF4A82, 0xE2B87A14, 0x7BB12BAE, 0x0CB61B38,
    0x92D28E9B, 0xE5D5BE0D, 0x7CDCEFB7, 0x0BDBDF21,
    0x86D3D2D4, 0xF1D4E242, 0x68DDB3F8, 0x1FDA836E,
    0x81BE16CD, 0xF6B9265B, 0x6FB077E1, 0x18B74777,
    0x88085AE6, 0xFF0F6A70, 0x66063BCA, 0x11010B5C,
    0x8F659EFF, 0xF862AE69, 0x616BFFD3, 0x166CCF45,
    0xA00AE278, 0xD70DD2EE, 0x4E048354, 0x3903B3C2,
    0xA7672661, 0xD06016F7, 0x4969474D, 0x3E6E77DB,
    0xAED16A4A, 0xD9D65ADC, 0x40DF0B66, 0x37D83BF0,
    0xA9BCAE53, 0xDEBB9EC5, 0x47B2CF7F, 0x30B5FFE9,
    0xBDBDF21C, 0xCABAC28A, 0x53B39330, 0x24B4A3A6,
    0xBAD03605, 0xCDD70693, 0x54DE5729, 0x23D967BF,
    0xB3667A2E, 0xC4614AB8, 0x5D681B02, 0x2A6F2B94,
    0xB40BBE37, 0xC30C8EA1, 0x5A05DF1B, 0x2D02EF8D
};

// Calculate CRC32
uint32_t AA_Redsun_AT32F421::crc32_calculate(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFF;

    while (len--)
    {
        crc = crc32_table[(crc ^ *data++) & 0xFF] ^ (crc >> 8);
    }

    return crc ^ 0xFFFFFFFF;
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
    uint32_t crc32 = 0,crc32_param = 0;
    crc32 = crc32_calculate((uint8_t *)0X08010000, 0xf0000);
    crc32_param = crc32_calculate((uint8_t *)0X08000000, 0x10000);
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
            if(command.command == MAV_CMD_USER_4)
            {
                command.command = MAV_CMD_USER_4;
                command.param1 = crc32;
                command.param2 = crc32_param;
                send_command_long(&command);
            }
        }
        
        // Sleep the thread to avoid excessive CPU usage
        hal.scheduler->delay(20);
    }
}