#pragma once

//#include "AP_Airspeed_config.h"

#if 1//AA_Redsun_ST32Serial_ENABLED

//#include "AP_Airspeed_Backend.h"
#include <AP_HAL/AP_HAL.h>

#define USERHOOK_50HZLOOP

typedef struct{
	uint8_t crc8;
	uint8_t type;
	uint16_t time;
	uint8_t len;
	uint8_t data[250];
}CRC_PACK;

class AA_Redsun_AT32Serial
{
public:

    bool init();

    bool get_airspeed(float &airspeed);

    bool get_temperature(float &temperature);

    static uint8_t crc8(uint8_t *data, uint8_t length);

private:

    AP_HAL::OwnPtr<AP_HAL::Device> _dev;
    // pointer to serial uart
    AP_HAL::UARTDriver *_uart = nullptr; 

    CRC_PACK crc_pack;
    uint16_t rx_index;


    // add a single character to the buffer and attempt to decode
    // returns true if a complete sentence was successfully decoded
    // distance should be pulled directly from _distance_m member
    bool decode(char c);

    // decode the just-completed term
    // returns true if new sentence has just passed checksum test and is validated
    bool decode_latest_term();

    // enum for handled messages
    enum sentence_types : uint8_t {
        TPYE_MTW = 0,
        TYPE_VHW,
    };


    // message decoding related members
    char _term[15];                         // buffer for the current term within the current sentence
    uint8_t _term_offset;                   // offset within the _term buffer where the next character should be placed
    uint8_t _term_number;                   // term index within the current sentence
    float _speed;                           // speed in m/s
    float _temp;                            // temp in deg c
    uint8_t _checksum;                      // checksum accumulator
    bool _term_is_checksum;                 // current term is the checksum
    bool _sentence_done;                    // has the current term already been decoded
    bool _sentence_valid;                   // is the decodeing valid so far
    sentence_types _sentence_type;          // the sentence type currently being processed

    // Store the temp ready for a temp request
    float _temp_sum;
    uint16_t _temp_count;

    // store last sent speed and temp as update rate is slow
    float _last_temp;
    float _last_speed;

    // time last message was received
    uint32_t _last_update_ms;
};

#endif  // AA_Redsun_ST32Serial_ENABLED