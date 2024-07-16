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
/*
 *   NMEA Sensor driver for VHW ans MTW messages over Serial
 *   https://gpsd.gitlab.io/gpsd/NMEA.html#_vhw_water_speed_and_heading
 *   https://gpsd.gitlab.io/gpsd/NMEA.html#_mtw_mean_temperature_of_water
 */

#include "AA_Flytouav_AT32Serial.h"

#if 1//AA_Flytouav_ST32Serial_ENABLED

#include <AP_Vehicle/AP_Vehicle_Type.h>
#if 1//APM_BUILD_TYPE(APM_BUILD_Rover) || APM_BUILD_TYPE(APM_BUILD_ArduSub) 

//#include "AP_Airspeed.h"
#include <AP_SerialManager/AP_SerialManager.h>

#include <GCS_MAVLink/GCS.h>
#include <AP_HAL_ChibiOS/hwdef/common/flash.h>

#define TIMEOUT_MS 2000

extern const AP_HAL::HAL& hal;

const char asc[]={
    "0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ"
};

const char asc2[]={
    "abcdefghijklmnopqrstuvwxyz0123456789"
};

uint8_t lic[12];

// Function: shift the whole array right by N positions
void rightShiftAndFill(uint8_t buf[], int n) {
    int i, j;
    uint8_t temp;

    for (i = 0; i < n; i++) {
        temp = buf[11];
        for (j = 11; j > 0; j--) {
            buf[j] = buf[j - 1];
        }
        buf[0] = temp;
    }
}

bool AA_Flytouav_AT32Serial::init()
{
    const AP_SerialManager& serial_manager = AP::serialmanager();

    uint8_t  uid2[MAVLINK_MSG_AUTOPILOT_VERSION_FIELD_UID2_LEN] = {0};

    uint8_t uid_len = sizeof(uid2); // taken as reference and modified
                                    // by following call:
    hal.util->get_system_id_unformatted(uid2, uid_len);

    /*GCS_SEND_TEXT(MAV_SEVERITY_INFO, "UID:%02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X%02X%02X %02X%02X",\
        uid2[0],uid2[1],uid2[2],uid2[3],uid2[4],uid2[5],uid2[6],uid2[7],uid2[8],uid2[9],uid2[10],uid2[11],uid2[12],\
        uid2[13],uid2[14],uid2[15],uid2[16],uid2[17]);*/

    for(int i=0;i<sizeof(lic);i++)
    {
        lic[i] = asc[(uid2[i]^asc2[i]) % (sizeof(asc)-1)];
    }
    rightShiftAndFill(lic, crc8(lic, 12));
    for (int i = 0; i < 12; i++)
    {
        lic[i] = asc[(lic[i] ^ asc2[i]) % (sizeof(asc)-1)];
    }

    _uart = serial_manager.find_serial(AP_SerialManager::SerialProtocol_AT32, 0);
    if (_uart == nullptr) {
        return false;
    }

    memset((uint8_t *)&crc_pack,0,sizeof(crc_pack));

    //set_bus_id(AP_HAL::Device::make_bus_id(AP_HAL::Device::BUS_TYPE_SERIAL,0,0,0));

    _uart->begin(serial_manager.find_baudrate(AP_SerialManager::SerialProtocol_AT32, 0));

    // make sure this sensor cannot be used in the EKF
    //set_use(0);

    // must set use zero offset to pass offset check for health
    //set_use_zero_offset();
    return true;
}

uint8_t AA_Flytouav_AT32Serial::crc8(uint8_t *data, uint8_t length)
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

int uint8_to_hex(uint8_t *p,uint8_t *data,uint8_t len)
{
    int i;
    for(i=0; i<len; i++)
    {
        *p = (*data >> 4);
        if(*p > 9)
        {
            *p = *p-10 + 'A';
        }else
        {
            *p += '0';
        }
        p++;
        *p = *data & 0x0f;
        if(*p > 9)
        {
            *p = *p-10 + 'A';
        }else
        {
            *p += '0';
        }
        p++;
        data++;
    }
    return 0;
}

int32_t find_license32(uint32_t start,uint16_t struct_len,uint16_t cnt)
{
    uint32_t i,j;
    uint32_t *p=(uint32_t *)start;
    for(i=start;i<start+struct_len*cnt;i+=struct_len)
    {
        for(j=0;j<struct_len;j+=4)
        {
            if(*p != 0xffffffff)
            {
                continue;
            }
        }
        if(j >= struct_len)
        {
            return i;
        }
    }
    return -1;
}

int32_t offset = 0;
int strcmp(uint8_t *p);
// read the from the sensor
bool AA_Flytouav_AT32Serial::get_airspeed(float &airspeed)
{
    if (_uart == nullptr) {
        return false;
    }

    uint32_t now = AP_HAL::millis();

    // read any available lines from the sensor
    int16_t nbytes = _uart->available();
    if(nbytes > 0)
    {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "uart_rx:%d",nbytes);
        _uart->write("receiver ok!\r\n");
        crc_pack.len += nbytes;
    }else
    {
        if(rx_index < sizeof(crc_pack.data) && rx_index > 0)
        {
            char printbuf[64]={"receiver pack ok!len="};
            uint8_t uid[MAVLINK_MSG_AUTOPILOT_VERSION_FIELD_UID2_LEN];
            uint8_t uid_len = sizeof(uid);
            if(strcmp(crc_pack.data) >= 0 && crc_pack.len == 12)
            {
                stm32_flash_write(0x08008000-16, crc_pack.data, 12);
            }
            printbuf[21] = crc_pack.len%1000/100 + '0';
            printbuf[22] = crc_pack.len%100/10 + '0';
            printbuf[23] = crc_pack.len%10 + '0';
            printbuf[24] = ' ';
            uint8_to_hex((uint8_t *)printbuf+25,(uint8_t*)(0x08008000-16),12);
            printbuf[49] = '\r';
            printbuf[50] = '\n';
            printbuf[51] = '\0';
            _uart->write(printbuf);

            printbuf[0] = 'u';
            printbuf[1] = 'i';
            printbuf[2] = 'd';
            printbuf[3] = ':';
            hal.util->get_system_id_unformatted(uid, uid_len);
            uint8_to_hex((uint8_t *)printbuf+10,uid,1);
            uint8_to_hex((uint8_t *)printbuf+8,uid+1,1);
            uint8_to_hex((uint8_t *)printbuf+6,uid+2,1);
            uint8_to_hex((uint8_t *)printbuf+4,uid+3,1);
            printbuf[12] = ' ';
            uint8_to_hex((uint8_t *)printbuf+19,uid+4,1);
            uint8_to_hex((uint8_t *)printbuf+17,uid+5,1);
            uint8_to_hex((uint8_t *)printbuf+15,uid+6,1);
            uint8_to_hex((uint8_t *)printbuf+13,uid+7,1);
            printbuf[21] = ' ';
            uint8_to_hex((uint8_t *)printbuf+28,uid+8,1);
            uint8_to_hex((uint8_t *)printbuf+26,uid+9,1);
            uint8_to_hex((uint8_t *)printbuf+24,uid+10,1);
            uint8_to_hex((uint8_t *)printbuf+22,uid+11,1);
            printbuf[30] = '\r';
            printbuf[31] = '\n';
            printbuf[32] = '\0';
            _uart->write(printbuf);

            crc_pack.len = 0;
        }
        rx_index = 0;
    }
    while (nbytes-- > 0) {
        int16_t c = _uart->read();
        if (c==-1) {
            return false;
        }
        crc_pack.data[rx_index] = c;
        rx_index++;
        if(rx_index >= sizeof(crc_pack.data))
        {
            rx_index = sizeof(crc_pack.data)-1;
        }
    }

    return (now - _last_update_ms) < TIMEOUT_MS;
}


// add a single character to the buffer and attempt to decode
// returns true if a complete sentence was successfully decoded
bool AA_Flytouav_AT32Serial::decode(char c)
{
    switch (c) {
    case ',':
        // end of a term, add to checksum
        _checksum ^= c;
        FALLTHROUGH;
    case '\r':
    case '\n':
    case '*':
    {
        if (!_sentence_done && _sentence_valid) {
            // null terminate and decode latest term
            _term[_term_offset] = 0;
            bool valid_sentence = decode_latest_term();

            // move onto next term
            _term_number++;
            _term_offset = 0;
            _term_is_checksum = (c == '*');
            return valid_sentence;
        }
        return false;
    }

    case '$': // sentence begin
        _term_number = 0;
        _term_offset = 0;
        _checksum = 0;
        _term_is_checksum = false;
        _sentence_done = false;
        _sentence_valid = true;
        return false;
    }

    // ordinary characters are added to term
    if (_term_offset < sizeof(_term) - 1) {
        _term[_term_offset++] = c;
    }
    if (!_term_is_checksum) {
        _checksum ^= c;
    }

    return false;
}

// decode the most recently consumed term
// returns true if new sentence has just passed checksum test and is validated
bool AA_Flytouav_AT32Serial::decode_latest_term()
{
    // handle the last term in a message
    if (_term_is_checksum) {
        _sentence_done = true;
        uint8_t nibble_high = 0;
        uint8_t nibble_low  = 0;
        if (!hex_to_uint8(_term[0], nibble_high) || !hex_to_uint8(_term[1], nibble_low)) {
            return false;
        }
        const uint8_t checksum = (nibble_high << 4u) | nibble_low;
        return checksum == _checksum;
    }

    // the first term determines the sentence type
    if (_term_number == 0) {
        // the first two letters of the NMEA term are the talker ID.
        // we accept any two characters here.
        // actually expecting YX for MTW and VW for VHW
        if (_term[0] < 'A' || _term[0] > 'Z' ||
            _term[1] < 'A' || _term[1] > 'Z') {
            return false;
        }
        const char *term_type = &_term[2];
        if (strcmp(term_type, "MTW") == 0) {
            _sentence_type = TPYE_MTW;
        } else if (strcmp(term_type, "VHW") == 0) {
            _sentence_type = TYPE_VHW;
        } else {
            _sentence_valid = false;
        }
        return false;
    }

    if (_sentence_type == TPYE_MTW) {
        // parse MTW messages
        if (_term_number == 1) {
            _temp = strtof(_term, NULL);
        }
    } else if (_sentence_type == TYPE_VHW) {
        // parse VHW messages
        if (_term_number == 7) {
            _speed = strtof(_term, NULL) * 0.27777778f;
        }
    }

    return false;
}

#endif  // APM_BUILD_TYPE(APM_BUILD_Rover) || APM_BUILD_TYPE(APM_BUILD_ArduSub) 

#endif  // AA_Flytouav_ST32Serial_ENABLED
