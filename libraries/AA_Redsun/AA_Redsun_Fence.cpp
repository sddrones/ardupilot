#include "AA_Redsun_Fence.h"
#include <GCS_MAVLink/GCS.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <stdio.h>

AA_Redsun_Fence *AA_Redsun_Fence::_singleton;
//AA_Redsun_Fence::is_data_available = false;
bool AA_Redsun_Fence::is_data_available;

// table of user settable parameters
// const AP_Param::GroupInfo AA_Redsun_Fence::var_info[] = {
//     // @Param: _TYPE
//     // @DisplayName: 1st GPS type
//     // @Description: GPS type of 1st GPS
//     // @Values: 0:None,1:AUTO,2:uBlox,5:NMEA,6:SiRF,7:HIL,8:SwiftNav,9:DroneCAN,10:SBF,11:GSOF,13:ERB,14:MAV,15:NOVA,16:HemisphereNMEA,17:uBlox-MovingBaseline-Base,18:uBlox-MovingBaseline-Rover,19:MSP,20:AllyStar,21:ExternalAHRS,22:DroneCAN-MovingBaseline-Base,23:DroneCAN-MovingBaseline-Rover,24:UnicoreNMEA,25:UnicoreMovingBaselineNMEA,26:SBF-DualAntenna
//     // @RebootRequired: True
//     // @User: Advanced
//     AP_GROUPINFO("_TYPE",    0, AA_Redsun_Fence, _type[0], 1),

//     // @Param: _TYPE2
//     // @CopyFieldsFrom: GPS_TYPE
//     // @DisplayName: 2nd GPS type
//     // @Description: GPS type of 2nd GPS
//     AP_GROUPINFO("_TYPE2",   1, AA_Redsun_Fence, _type[1], 0),

//     // @Param: _NAVFILTER
//     // @DisplayName: Navigation filter setting
//     // @Description: Navigation filter engine setting
//     // @Values: 0:Portable,2:Stationary,3:Pedestrian,4:Automotive,5:Sea,6:Airborne1G,7:Airborne2G,8:Airborne4G
//     // @User: Advanced
//     AP_GROUPINFO("_NAVFILTER", 2, AA_Redsun_Fence, _navfilter, 8),

//     AP_GROUPEND
// };

/******************************************************************************
 * Name:    CRC-16/IBM          x16+x15+x2+1
 * Poly:    0x8005
 * Init:    0x0000
 * Refin:   True
 * Refout:  True
 * Xorout:  0x0000
 * Alias:   CRC-16,CRC-16/ARC,CRC-16/LHA
 *****************************************************************************/
uint16_t AA_Redsun_Fence::crc16_ibm(uint8_t *data, uint32_t length) const{
    uint8_t i;
    uint16_t crc = 0;        // Initial value
    while (length--) {
        crc ^= *data++;        // crc ^= *data; data++;
        for (i = 0; i < 8; ++i) {
            if (crc & 1)
                crc = (crc >> 1) ^ 0xA001;        // 0xA001 = reverse 0x8005
            else
                crc = (crc >> 1);
        }
    }
    return crc;
}

extern const AP_HAL::HAL& hal;

AA_Redsun_Fence::AA_Redsun_Fence(/* args */)
{
    //AP_Param::setup_object_defaults(this, var_info);
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_GPS must be singleton");
    }
    _singleton = this;
}

int AA_Redsun_Fence::init(void) const
{
    Redsun_Fence_Def *fence;
    uint32_t crc_len = 0;
    int ret = -1;
    is_data_available = false;
    fence = (Redsun_Fence_Def*)FENCE_START_ADDR;
    if (!((uint32_t)fence->next + FENCE_START_ADDR > (uint32_t)fence 
            && (uint32_t)fence->next + FENCE_START_ADDR < 0X08100000-0x10))
    {
        return ret;//translated
    }
    switch(fence->type)
    {
        case Fence_Type_Point:
        case Fence_Type_Allow_Point:
            crc_len = fence->size * 12 + ((uint32_t)&fence->gps - (uint32_t)&fence->type);
            break;
        case Fence_Type_Polygon:
        case Fence_Type_Allow_Polygon:
            crc_len = fence->size * 8 + ((uint32_t)&fence->gps - (uint32_t)&fence->type);
            break;
        default: crc_len = 0;break;
    }
    if((uint32_t)fence->next + FENCE_START_ADDR - (uint32_t)fence == crc_len + 2 && crc_len > 0)
    {
        if(fence->crc16 == crc16_ibm((uint8_t*)&fence->type,crc_len))
        {
            is_data_available = true;
            ret = 0;
        }
    }
    //LOG_INFO(MAV_SEVERITY_INFO, "AA_Redsun_Fence::init() ret=%d\n",ret);

    return ret;
}

// translated（translated）
float AA_Redsun_Fence::distance_between_two_points_simple(float lat_1, float lng_1, float lat_2, float lng_2) const{
    float delta_lat = lat_2 - lat_1;
    float delta_lng = lng_2 - lng_1;
    float lat_mean = lat_1 * M_PI / 180.0;
    float distance = sqrtF((delta_lat * 110574) * (delta_lat * 110574) + (delta_lng * 111320 * cosF(lat_mean)) * (delta_lng * 111320 * cosF(lat_mean)));
    return distance;
}

bool AA_Redsun_Fence::isPointInSideRally(GPSPointAndDistance *point_rally,const GPSPoint& point,uint16_t size) const
{
    for (uint16_t i = 0; i < size; i++) {
        const GPSPointAndDistance& v1 = point_rally[i];
        if(distance_between_two_points_simple(v1.latitude,v1.longitude,point.latitude,point.longitude) <= v1.distance)
        {//translated，translated。
            return true;
        }
    }
    return false;
}

bool AA_Redsun_Fence::isPointInsidePolygon(GPSPoint *polygon, const GPSPoint& point,uint16_t size) const
{
    int intersectionCount = 0;
    bool ret = false;
    for (uint16_t i = 0; i < size; i++) {
        const GPSPoint& v1 = polygon[i];
        const GPSPoint& v2 = polygon[(i + 1) % size];

        // translated
        if ((v1.latitude > point.latitude)!= (v2.latitude > point.latitude) &&
            point.longitude < (v2.longitude - v1.longitude) * (point.latitude - v1.latitude) / (v2.latitude - v1.latitude) + v1.longitude) {
            intersectionCount++;
        }
    }
    ret = intersectionCount % 2 == 1;
    //LOG_INFO(MAV_SEVERITY_INFO, "AA_Redsun_Fence::isPointInsidePolygon ret=%d\n",ret);
    return ret;
}

bool AA_Redsun_Fence::isPointInsideNoFlyZone(float lat,float lng,float alt) const
{
    uint32_t crc_len = 0;
    uint16_t fence_check_flag = 0;
    bool ret = true;//translated
    Redsun_Fence_Def *fence;
    GPSPoint gpspoint;
    gpspoint.latitude = lat;
    gpspoint.longitude = lng;
    fence = (Redsun_Fence_Def*)FENCE_START_ADDR;
    
    if (!((uint32_t)fence->next + FENCE_START_ADDR > (uint32_t)fence 
            && (uint32_t)fence->next + FENCE_START_ADDR < 0X08100000-0x10))
    {
        return ret;//translated
    }
    //translated！translated，translated，translated。
    for(;fence != nullptr;)
    {
        switch(fence->type)
        {
            case Fence_Type_Point:
            case Fence_Type_Allow_Point:
                crc_len = fence->size * 12 + ((uint32_t)&fence->gps - (uint32_t)&fence->type);
                break;
            case Fence_Type_Polygon:
            case Fence_Type_Allow_Polygon:
                crc_len = fence->size * 8 + ((uint32_t)&fence->gps - (uint32_t)&fence->type);
                break;
            default: crc_len = 0;break;
        }
        if((uint32_t)fence->next + FENCE_START_ADDR - (uint32_t)fence == crc_len + 2 && crc_len > 0)
        {
            if(fence->crc16 == crc16_ibm((uint8_t*)&fence->type,crc_len))
            {
                
                switch(fence->type)
                {
                    case Fence_Type_Allow_Point:
                    {
                        GPSPointAndDistance *p = (GPSPointAndDistance *)&fence->gps;
                        if(isPointInSideRally(p,gpspoint,fence->size))
                        {
                            //gcs().send_text(MAV_SEVERITY_INFO,"In the inclusion point fence!");
                            return false;//translated，translated，translatedfalse。
                        }
                    }break;
                    case Fence_Type_Allow_Polygon:
                    {
                        GPSPoint *p = (GPSPoint *)&fence->gps;
                        if(isPointInsidePolygon(p,gpspoint,fence->size))
                        {
                            //gcs().send_text(MAV_SEVERITY_INFO,"In the inclusion polygon fence!");
                            return false;//translated，translated，translatedfalse。
                        }
                    }break;
                    case Fence_Type_Point:
                    {
                        GPSPointAndDistance *p = (GPSPointAndDistance *)&fence->gps;
                        if(isPointInSideRally(p,gpspoint,fence->size))
                        {
                            //gcs().send_text(MAV_SEVERITY_INFO,"In the point fence!");
                            fence_check_flag |= Fence_Type_Point;
                        }
                    }break;
                    case Fence_Type_Polygon:
                    {
                        GPSPoint *p = (GPSPoint *)&fence->gps;
                        if(isPointInsidePolygon(p,gpspoint,fence->size))
                        {
                            //gcs().send_text(MAV_SEVERITY_INFO,"In the polygon fence!");
                            fence_check_flag |= Fence_Type_Polygon;
                        }
                    }break;
                }
            }else
            {
                break;
            }
        }else
        {
            break;//translated
        }
        /******************* translated ****************/
        if ((uint32_t)fence->next + FENCE_START_ADDR > (uint32_t)fence 
                    && (uint32_t)fence->next + FENCE_START_ADDR < 0X08100000-0x10)
        {
            fence = (Redsun_Fence_Def *)((uint32_t)fence->next + FENCE_START_ADDR);
        }else
        {
            break;//translated
        }
    }
    if(fence_check_flag > 0)
    {
        ret = true;
    }else
    {
        ret = false;
    }
    return ret;
}

namespace AP {

AA_Redsun_Fence &redsun_fence()
{
    return *AA_Redsun_Fence::get_singleton();
}

};

AA_Redsun_Fence::~AA_Redsun_Fence()
{
    //LOG_INFO(MAV_SEVERITY_INFO, "AA_Redsun_Fence::~AA_Redsun_Fence()\n");
}
