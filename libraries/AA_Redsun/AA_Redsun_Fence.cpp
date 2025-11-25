#include "AA_Redsun_Fence.h"
#include <AP_HAL/system.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <stdio.h>

AA_Redsun_Fence *AA_Redsun_Fence::_singleton;
//AA_Redsun_Fence::is_data_available = false;
bool AA_Redsun_Fence::is_data_available;
AA_Redsun_FIFO AA_Redsun_Fence::fifo(FIFO_READ_BUF_MAX);
uint16_t AA_Redsun_Fence::period_cnt;
uint32_t AA_Redsun_Fence::offset_addr;
uint8_t *AA_Redsun_Fence::fifo_read_buf;
uint16_t AA_Redsun_Fence::sys_crc;
// translatedisPointInsideNoFlyZonetranslatedInitialize
float AA_Redsun_Fence::pending_lat = 0.0f;
float AA_Redsun_Fence::pending_lng = 0.0f;
float AA_Redsun_Fence::pending_alt = 0.0f;
bool AA_Redsun_Fence::has_pending_request = false;
bool AA_Redsun_Fence::last_result = true;  // translated（translatedsafe）
bool AA_Redsun_Fence::result_ready = false;  // translated
HAL_Semaphore AA_Redsun_Fence::sem;
HAL_BinarySemaphore *AA_Redsun_Fence::request_sem = nullptr;
HAL_BinarySemaphore *AA_Redsun_Fence::result_sem = nullptr;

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

bool AA_Redsun_Fence::erase_sector(uint32_t page) const
{
    for (uint8_t i=0; i<5; i++) {
        /*
          a sector erase stops the whole MCU. We need to setup a long
          expected delay, and not only when running in the main
          thread.  We can't use EXPECT_DELAY_MS() as it checks we are
          in the main thread
         */
        EXPECT_DELAY_MS(1000);
        if (hal.flash->erasepage(page)) {
            //hal.flash->write(0x080e0000,(void *)0x08010000,0x10000);
            return true;
        }
        hal.scheduler->delay(1);
    }
    return false;
}

bool AA_Redsun_Fence::check_fence_empty(void) const
{
    uint32_t *p32data = (uint32_t*)FENCE_START_ADDR;
    for(int i=0;i<FIFO_READ_BUF_MAX;i++)
    {
        if(p32data[i] != 0xffffffff)
        {
            return false;
        }
    }
    return true;
}

bool AA_Redsun_Fence::period_callback(void) const
{
    bool ret = false;
    if(period_cnt>0)
    {
        period_cnt--;
        if(period_cnt == 0)
        {
            //translatedfifotranslated，translated。
            uint8_t *p = fifo_read_buf;
            for(int j=0;j<FIFO_READ_BUF_MAX + 1;j++)//+1translated。
            {
                if(!fifo.dequeue(*p))
                {//translated
                    if(j > 0)
                    {
                        if( j & 1)
                        {//translatedbytestranslated。
                            fifo_read_buf[j] = 0xff;
                            ret = hal.flash->write(FENCE_START_ADDR + offset_addr - offset_addr % FIFO_READ_BUF_MAX,fifo_read_buf,j+1);
                        }else
                        {
                            ret = hal.flash->write(FENCE_START_ADDR + offset_addr - offset_addr % FIFO_READ_BUF_MAX,fifo_read_buf,j);
                        }
                    }
                    return ret;
                }
                p++;
            }
        }
    }
    return ret;
}

extern "C"{
    void Set_ReadOut_Protection_Level(void);
}

bool AA_Redsun_Fence::fence_write(uint8_t *buf,uint32_t len,uint32_t offset) const
{
    bool ret = true;
    if(offset == 0)
    {  
        #ifdef FLASH_READOUT_PROTECTION
        //gcs().send_text(MAV_SEVERITY_INFO,"Set_ReadOut_Protection_Level()");
        Set_ReadOut_Protection_Level();
        //gcs().send_text(MAV_SEVERITY_INFO,"Set_ReadOut_Protection_Level() OK");
        #endif
        fifo.reset();
    }
    // translated
    for (int i = 0; i < len; i++) {
        if (!(fifo.enqueue(buf[i] ^ *(uint8_t *)(SYS_CRC_START + offset + sys_crc + i)))) 
        {//translated，translated。
            uint8_t *p = fifo_read_buf;
            for(int j=0;j<FIFO_READ_BUF_MAX;j++)
            {
                if(!fifo.dequeue(*p))
                {//translated
                    return false;
                }
                p++;
            }
            if (!(fifo.enqueue(buf[i]))) //translated，translated。
            {
                return false;
            }
            ret = hal.flash->write(FENCE_START_ADDR + offset - offset % FIFO_READ_BUF_MAX,fifo_read_buf,FIFO_READ_BUF_MAX);
        }
    }
    offset_addr = offset;
    period_cnt = 15;//translated0.3translated，translatedfifotranslated。
    //bool ret;
    //ret = hal.flash->write(FENCE_START_ADDR + offset,buf,len);
    return ret;
}

AA_Redsun_Fence::AA_Redsun_Fence(/* args */)
{
    //AP_Param::setup_object_defaults(this, var_info);
    if (_singleton != nullptr) {
        AP_HAL::panic("AP_GPS must be singleton");
    }
    _singleton = this;
}

AA_Redsun_Fence::AA_Redsun_Fence(bool create_thread)
{
    // Initializetranslated（translatedInitialize）
    if (request_sem == nullptr) {
        request_sem = new HAL_BinarySemaphore(false);  // falsetranslated
    }
    
    // Initializetranslated（translatedInitialize）
    if (result_sem == nullptr) {
        result_sem = new HAL_BinarySemaphore(false);  // falsetranslated
    }
    
    if(create_thread)
    {
        if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AA_Redsun_Fence::thread_ftp_write, void),
                                      "thread2", 512, AP_HAL::Scheduler::PRIORITY_IO, -1)) {
            //ret = -1;
        }
    }
}

void AA_Redsun_Fence::thread_ftp_write(void)
{
    sys_crc = get_system_crc();
    while(true)
    {
        // translatedetc.translated，translated，translated
        if (request_sem != nullptr) {
            request_sem->wait_blocking();  // translatedetc.translated
        } else {
            // translatedInitialize，translated
            hal.scheduler->delay(200);
        }
        
        // translatedisPointInsideNoFlyZonetranslated
        bool need_process = false;
        float lat_to_process = 0.0f;
        float lng_to_process = 0.0f;
        float alt_to_process = 0.0f;
        
        {
            // translated
            WITH_SEMAPHORE(sem);
            if (has_pending_request) {
                need_process = true;
                lat_to_process = pending_lat;
                lng_to_process = pending_lng;
                alt_to_process = pending_alt;
                has_pending_request = false;  // translated
            }
        }
        
        // translated，translated
        if (need_process) {
            // translated
            bool result = _isPointInsideNoFlyZone_impl(lat_to_process, lng_to_process, alt_to_process);
            
            // translatedetc.translated
            {
                WITH_SEMAPHORE(sem);
                last_result = result;
                result_ready = true;  // translated
            }
            
            // translated，translatedetc.translated
            if (result_sem != nullptr) {
                result_sem->signal();
            }
        }
    }
}

uint16_t AA_Redsun_Fence::get_system_crc() const
{
    //WITH_SEMAPHORE(sem_write);
    uint16_t ret;
    // uint64_t start_time, end_time;
    // start_time =AP_HAL::millis();
    ret = crc16_ibm((uint8_t *)SYS_CRC_START,FENCE_START_ADDR - SYS_CRC_START);
    // end_time = AP_HAL::millis();
    // uint64_t execution_time = end_time - start_time;
    // gcs().send_text(MAV_SEVERITY_INFO, "Function execution time: %llu ms", execution_time);
    return ret;
}

int AA_Redsun_Fence::init(void) const
{
    Redsun_Fence_Def *fence;
    uint32_t crc_len = 0;
    int ret = -1;
    is_data_available = false;
    period_cnt = 0;
    offset_addr = 0;

    AA_Redsun_Fence redsun_fence_t(true);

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
        // translated：translatedetc.（translated），translated
        float delta_lat = v2.latitude - v1.latitude;
        if (fabsf(delta_lat) < 1e-6f) {
            // translated：translated
            // translatedetc.translated，translated，translated
            float delta_lat_point = point.latitude - v1.latitude;
            if (fabsf(delta_lat_point) < 1e-6f) {
                // translated，translated
                if ((v1.longitude <= point.longitude && point.longitude <= v2.longitude) ||
                    (v2.longitude <= point.longitude && point.longitude <= v1.longitude)) {
                    intersectionCount++;
                }
            }
            // translatedetc.translated，translated，translated
        } else {
            // translated：translated
            if ((v1.latitude > point.latitude) != (v2.latitude > point.latitude) &&
                point.longitude < (v2.longitude - v1.longitude) * (point.latitude - v1.latitude) / delta_lat + v1.longitude) {
                intersectionCount++;
            }
        }
    }
    ret = intersectionCount % 2 == 1;
    //LOG_INFO(MAV_SEVERITY_INFO, "AA_Redsun_Fence::isPointInsidePolygon ret=%d\n",ret);
    return ret;
}

// translated：translated
bool AA_Redsun_Fence::_isPointInsideNoFlyZone_impl(float lat,float lng,float alt) const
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
    // translated，translatedFlashtranslated
    uint32_t visited_count = 0;
    const uint32_t MAX_FENCE_COUNT = 1000;  // translated，translated
    uint32_t prev_fence_addr = (uint32_t)fence;  // translatedfencetranslated
    uint32_t start_fence_addr = (uint32_t)fence;  // translated
    
    for(;fence != nullptr && visited_count < MAX_FENCE_COUNT;)
    {
        visited_count++;
        uint32_t current_fence_addr = (uint32_t)fence;
        
        // translated（translated）
        if (visited_count > 1 && current_fence_addr == start_fence_addr) {
            return true;  // translated，translated
        }
        
        // translated（translated）
        if (visited_count > 1 && current_fence_addr <= prev_fence_addr) {
            return true;  // translated，translated
        }
        prev_fence_addr = current_fence_addr;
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
    if(fence_check_flag > 0 || visited_count >= MAX_FENCE_COUNT)
    {
        ret = true;//translatedfencetranslated，translatedtrue
    }else
    {
        ret = false;
    }
    return ret;
}

// translated：translated，translatedparametertranslated
// wait_for_result: true=etc.translated, false=translated（translated）
bool AA_Redsun_Fence::isPointInsideNoFlyZone(float lat,float lng,float alt, bool wait_for_result) const
{
    bool result;
    
    {
        // translated
        // translated
        WITH_SEMAPHORE(sem);
        
        // translatedparameter
        pending_lat = lat;
        pending_lng = lng;
        pending_alt = alt;
        has_pending_request = true;
        result_ready = false;  // translated
        
        // translated（translated）
        result = last_result;
    }  // translated sem translated（WithSemaphore translated）
    
    // translated，translated
    // translated sem translated，translatedsafetranslated
    if (request_sem != nullptr) {
        request_sem->signal();
    }
    
    // translatedetc.translated
    if (wait_for_result && result_sem != nullptr) {
        // etc.translated，translated1000ms（1translated），translatedetc.translated
        if (result_sem->wait(1000000)) {  // waitparametertranslated，1000000translated=1translated
            // translated，translated
            WITH_SEMAPHORE(sem);
            result = last_result;
        } else {
            // translated，translated
            // result translated last_result translated
        }
    }
    
    // translated
    return result;
}

int AA_Redsun_Fence::get_fence_file_size() const
{
    uint32_t crc_len = 0;
    int file_size = 0;
    Redsun_Fence_Def *fence;
    fence = (Redsun_Fence_Def*)FENCE_START_ADDR;
    
    if (!((uint32_t)fence->next + FENCE_START_ADDR > (uint32_t)fence 
            && (uint32_t)fence->next + FENCE_START_ADDR < 0X08100000-0x10))
    {
        return -1;//translated
    }
 
    // translated，translatedFlashtranslated
    uint32_t visited_count = 0;
    const uint32_t MAX_FENCE_COUNT = 1000;  // translated，translated
    uint32_t prev_fence_addr = (uint32_t)fence;  // translatedfencetranslated
    uint32_t start_fence_addr = (uint32_t)fence;  // translated
    
    for(;fence != nullptr && visited_count < MAX_FENCE_COUNT;)
    {
        visited_count++;
        uint32_t current_fence_addr = (uint32_t)fence;
        
        // translated（translated）
        if (visited_count > 1 && current_fence_addr == start_fence_addr) {
            if(file_size > 0) {
                return file_size;  // translated
            }
            break;  // translated，translated
        }
        
        // translated（translated）
        if (visited_count > 1 && current_fence_addr <= prev_fence_addr) {
            if(file_size > 0) {
                return file_size;  // translated
            }
            break;  // translated，translated
        }
        prev_fence_addr = current_fence_addr;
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
            if(!(fence->crc16 == crc16_ibm((uint8_t*)&fence->type,crc_len)))
            {
                if(file_size > 0)
                {
                    return file_size;
                }
                break;//translated
            }
        }else
        {
            if(file_size > 0)
            {
                return file_size;
            }
            break;//translated
        }
        file_size += crc_len + 2;
        /******************* translated ****************/
        if ((uint32_t)fence->next + FENCE_START_ADDR > (uint32_t)fence 
                    && (uint32_t)fence->next + FENCE_START_ADDR < 0X08100000-0x10)
        {
            fence = (Redsun_Fence_Def *)((uint32_t)fence->next + FENCE_START_ADDR);
        }else
        {
            if(file_size > 0)
            {
                return file_size;
            }
            break;//translated
        }
    }
    return -1;
}

namespace AP {

AA_Redsun_Fence &redsun_fence()
{
    return *AA_Redsun_Fence::get_singleton();
}

};

AA_Redsun_Fence::~AA_Redsun_Fence()
{
    if(fifo_read_buf != nullptr)
    {
        delete[] fifo_read_buf;
    }
    //LOG_INFO(MAV_SEVERITY_INFO, "AA_Redsun_Fence::~AA_Redsun_Fence()\n");
}
