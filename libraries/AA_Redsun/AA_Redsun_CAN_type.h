////////////////////////////////CAN bus device addresses////////////////////////////////////
#define CAN_HENGKONG8_2ND_ADDR          (0x3fc)
#define CAN_FLIGHT_CTRL_HEARTBEAT_ADDR					(0X3FE)		//flight controller heartbeat receive address .
#define CAN_TO_UDISK_ADDR								(0X3FF)		//battery FATFS-to-CAN-to-USB-disk TX/RX address .
#define CAN_CMD_ADDR 		 							(0X400)		//common command receive address .
#define CAN_BAT1_ADDR									(0X401)		//battery 1 transmit address
#define CAN_BAT2_ADDR									(0X402)		//battery 2 transmit address
#define CAN_BAT3_ADDR									(0X403)		//battery 3 transmit address
#define CAN_BAT4_ADDR									(0X404)		//battery 4 transmit address
#define CAN_BAT5_ADDR									(0X405)		//battery 5 transmit address
#define CAN_BAT6_ADDR									(0X406)		//battery 6 transmit address
#define CAN_HENGKONG8_KEY_ADDR							(0X407)   //Hengkong 8 key board transmit address
#define CAN_CPUID_ADDR_1 								(0X500)		//common CPUID TX/RX address 1 .
#define CAN_CPUID_ADDR_2								(0X501)		//common CPUID TX/RX address 2 .
#define CAN_DATA_END_ADDR								(0X502)		//common data transfer end address .
#define CAN_CHARGER_HEARTBEAT_ADDR						(0X7FF)		//charger heartbeat receive address .

#define CAN2_CMD_ADDR										(0x601)   //CAN2 common command receive address .

/*CMD...ID identifies who sent the fast single-frame command
	single-frame command buf[8]has eight bytes
	buf[0]: CMD...ID
	buf[1]: command type low byte
	buf[2]: command type high byte
	buf[3]: DATA[0:7]
	buf[4]: DATA[8:15]
	buf[5]: DATA[16:23]
	buf[6]: DATA[31:24]
	buf[7]: crc
*/
typedef enum{
	FC_TYPE_CMD = 0,
	FC_TYPE_BAT_VOLT,//voltage in millivolts
	FC_TYPE_BAT_CURRENT,//current in milliamps
	FC_TYPE_BAT_TEMPERATURE,//temperature scaled by 10
	FC_TYPE_BAT_REMAIN_MAH,//remaining mAh
	FC_TYPE_BAT_REMAIN,//remaining percentage
	FC_TYPE_DISTANCE,//obstacle distance
	FC_TYPE_FIRE_ECO2,//CO2 concentration400ppm~5000ppm
	FC_TYPE_FIRE_ECH2O,//formaldehyde0~2000ug/m³
	FC_TYPE_FIRE_TVOC,//0~2000ug/m³
	FC_TYPE_FIRE_PM2_5,//PM2.5  0~999ug/m³
	FC_TYPE_FIRE_PM10,//PM10   0~1000ug/m³
	FC_TYPE_FIRE_TEMPERATURE,//7-in-1 sensor temperature scaled by 10
	FC_TYPE_FIRE_HUMIDITY,//7-in-1 sensor humidity scaled by 10
	FC_TYPE_FIRE_STATUS,//status of six heating heads bit: 0off  1:on
	FC_TYPE_FIRE_NEGATIVE_ION,//negative ion concentration per cm
	FC_TYPE_BAT_HEALTY,//health value
	FC_TYPE_BAT_CYCLE,//cycle count
	FC_TYPE_BAT_STATUS,//battery status
	FC_TYPE_BAT_CPUID1,//battery CPUID
	FC_TYPE_BAT_CPUID2,
	FC_TYPE_BAT_CPUID3,
	FC_TYPE_BAT_CELL1_CELL2_VOLT,//voltage of battery cells 1 and 2 data[0]:CELL1_L data[1]:CELL1_H data[2]:CELL2_L data[3]:CELL2_H
	FC_TYPE_BAT_CELL3_CELL4_VOLT,
	FC_TYPE_BAT_CELL5_CELL6_VOLT,
	FC_TYPE_BAT_CELL7_CELL8_VOLT,
	FC_TYPE_BAT_CELL9_CELL10_VOLT,
	FC_TYPE_BAT_CELL11_CELL12_VOLT,
	FC_TYPE_BAT_CELL13_CELL14_VOLT,
	FC_TYPE_LANDING_GEAR_STATUS,//landing gear status
	FC_TYPE_BAT_REMAIN_WH,//remaining watt-hours, float type
	FC_TYPE_TOF_DISTANCE_BELOW,//downward laser ranging distance, unit: mm, 0xffffffff indicates failure
	FC_TYPE_TOF_DISTANCE_FRONT,//forward laser ranging distance, unit: mm, 0xffffffff indicates failure
	
	
	FC_TYPE_CHARGER_VOLT = 500,
	FC_TYPE_CHARGER_CURRENT,
	FC_TYPE_CHARGER_TEMPERATURE,
	FC_TYPE_CHARGER_START,//type: VCU wakes the battery for charging. data: 32-byte charger ID
	FC_TYPE_CHARGER_STOP,//Stop charging								data:32translatedchargerID
	FC_TYPE_CHARGER_BAT_ON,//Battery power on							data:32translatedchargerID
	FC_TYPE_CHARGER_BAT_OFF,//Battery power off						data:32translatedchargerID
	FC_TYPE_CAN_BAT_ON,//type:CAN interface control board relay data: (0:open 1:closed)
	
	FC_TYPE_REQUIRE_CHARGER_VOLT = 600,
	FC_TYPE_REQUIRE_CHARGER_CURRENT,
	FC_TYPE_REQUIRE_CHARGER_TEMPERATURE,
}FLIGHT_CTRL_DATA_TYPE;

typedef enum{
	FC_CMD_LANDING_GEAR_OFF = 0,//landing gear off
	FC_CMD_LANDING_GEAR_ON,//landing gear on
	FC_CMD_FIRE_CHANNEL1,//heating channel1
	FC_CMD_FIRE_CHANNEL2,//heating channel2
	FC_CMD_FIRE_CHANNEL3,//heating channel3
	FC_CMD_FIRE_CHANNEL4,//heating channel4
	FC_CMD_FIRE_CHANNEL5,//heating channel5
	FC_CMD_FIRE_CHANNEL6,//heating channel6
	FC_CMD_MILLIMETER_WAVE_ON,
	FC_CMD_MILLIMETER_WAVE_OFF,
	FC_CMD_HEARTBEAT
}FLIGHT_CTRL_CMD_TYPE;

typedef enum{
	CMD_BAT1_ID = 1,//battery1
	CMD_BAT2_ID,//battery2
	CMD_BAT3_ID,//battery3
	CMD_BAT4_ID,//battery4
	CMD_BAT5_ID,//battery5
	CMD_BAT6_ID,//battery6
	CMD_CHARGER_ID,//charger
	CMD_FLIGHT_CTRL_ID,//flight controller
	CMD_CAN_TO_UDISK_ID,//CAN-to-USB-disk board
	CMD_HENGKENG8_ID,//Hengkong 8 main board
	CMD_FIRE_ID,//seven sensor data types and six-heater-head board
	CMD_BAT7_ID,//battery7
	CMD_BAT8_ID,//battery8
	CMD_BAT9_ID,//battery9
	CMD_BAT10_ID,//battery10
	CMD_BAT11_ID,//battery11
	CMD_BAT12_ID,//battery12
	CMD_BAT13_ID,//battery13
	CMD_BAT14_ID,//battery14
	CMD_BAT15_ID,//battery15
	CMD_BAT16_ID,//battery16
	CMD_BAT17_ID,//battery17
	CMD_BAT18_ID,//battery18
	CMD_BQ78350_TO_PC_ID1,//24   board ID for setting BQ78350 parameters from a PC over CAN
	CMD_BQ78350_TO_PC_ID2,
	CMD_BQ78350_TO_PC_ID3,
	CMD_BQ78350_TO_PC_ID4,
	CMD_BQ78350_TO_PC_ID5,
	CMD_BQ78350_TO_PC_ID6,
	CMD_BQ78350_TO_PC_ID7,
	CMD_BQ78350_TO_PC_ID8,
	CMD_BQ78350_TO_PC_ID9,
	CMD_BQ78350_TO_PC_ID10,
	CMD_BQ78350_TO_PC_ID11,
	CMD_BQ78350_TO_PC_ID12,
	CMD_BQ78350_TO_PC_ID13,
	CMD_BQ78350_TO_PC_ID14,
	CMD_BQ78350_TO_PC_ID15,
	CMD_BQ78350_TO_PC_ID16,
	CMD_BQ78350_TO_PC_ID17,
	CMD_BQ78350_TO_PC_ID18,//41
	
	CMD_CHARGER1_CAN2_ID=150,//charger 1 CAN2
	CMD_CHARGER2_CAN2_ID,
	CMD_CHARGER3_CAN2_ID,
	CMD_CHARGER4_CAN2_ID,
	CMD_CHARGER5_CAN2_ID,
	CMD_CHARGER6_CAN2_ID,
	CMD_CHARGER7_CAN2_ID,
	CMD_CHARGER8_CAN2_ID,
	CMD_CHARGER9_CAN2_ID,
	CMD_CHARGER10_CAN2_ID,
	CMD_CHARGER11_CAN2_ID,//charger 11 CAN2
	CMD_CHARGER12_CAN2_ID,
	CMD_CHARGER13_CAN2_ID,
	CMD_CHARGER14_CAN2_ID,
	CMD_CHARGER15_CAN2_ID,
	CMD_CHARGER16_CAN2_ID,
	CMD_CHARGER17_CAN2_ID,
	CMD_CHARGER18_CAN2_ID,
	CMD_CHARGER19_CAN2_ID,
	CMD_CHARGER20_CAN2_ID,
	CMD_CHARGER21_CAN2_ID,//charger 21 CAN2
	CMD_CHARGER22_CAN2_ID,
	CMD_CHARGER23_CAN2_ID,
	CMD_CHARGER24_CAN2_ID,
	CMD_CHARGER25_CAN2_ID,
	CMD_CHARGER26_CAN2_ID,
	CMD_CHARGER27_CAN2_ID,
	CMD_CHARGER28_CAN2_ID,
	CMD_CHARGER29_CAN2_ID,
	CMD_CHARGER30_CAN2_ID,
	CMD_CHARGER31_CAN2_ID,//charger 31 CAN2
	CMD_CHARGER32_CAN2_ID,
	CMD_VCU_CAN2_ID,
	CMD_CAN_BAT_ON_ID,//CAN interface control board ID

	/*****************Reserved below*********************/
	CMD_CAN_FRAME_START = 0xFD,	//First frame data start  buf[0]:command  buf[7...1]:7 bytes of data 
	CMD_CAN_FRAME_CONTINUE = 0XFE,	//Continuation frame     buf[0]:command  buf[7...1]:7 bytes of data 
	CMD_CAN_FRAME_END = 0XFF	//End frame         buf[0]:command  buf[2...1]:total byte count across multiple frames, maximum 65535 bytes。
											  //buf[6...3]:CRC32 of multi-frame data  buf[7]:CRC8 of the end frame
	/*********************************************/
}CAN_CMD_ID;//Device ID identifiers
