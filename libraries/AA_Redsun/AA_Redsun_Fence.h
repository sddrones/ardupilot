
#pragma once

#include <RC_Channel/RC_Channel.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>

#include <AP_HAL/Semaphores.h>
#include <AA_Redsun/AA_Redsun_FIFO.h>

#define REDSUN_FENCE_LOG
#if defined(REDSUN_FENCE_LOG)
    #define LOG_INFO(severity, format, args...) gcs().send_text(severity, format, ##args)
#else
    #define LOG_INFO(severity, format, args...)
#endif

#define FENCE_START_ADDR 0X080E0000
#define SYS_CRC_START 0x08010000
#define FENCE_HEAD  0XFEFCFAFB
#define FIFO_READ_BUF_MAX ((uint32_t)1024)

enum Fence_Type
{
    Fence_Type_Polygon = 1L<<0,//translated
    Fence_Type_Point = 1L<<1,//translated
    Fence_Type_Allow_Polygon = 1L<<2,//translated
    Fence_Type_Allow_Point = 1L<<3//translated
};

// translatedGPStranslated，translated
struct GPSPoint {
    float latitude;   // translated
    float longitude;  // translated
};

struct GPSPointAndDistance {
    float distance;   // translated
    float latitude;   // translated
    float longitude;  // translated
};

struct Redsun_Fence_Def{
    uint16_t crc16;
    uint16_t type;
    uint16_t hight;
    uint16_t size;
    Redsun_Fence_Def *next;  // translated
    GPSPoint gps[];
};


class AA_Redsun_Fence
{
private:
    /* data */
    static AA_Redsun_Fence *_singleton;
    static AA_Redsun_FIFO fifo;
    static uint16_t sys_crc;
    // translatedisPointInsideNoFlyZonetranslated
    static float pending_lat;      // translated
    static float pending_lng;      // translated
    static float pending_alt;      // translated
    static bool has_pending_request;  // translated
    static bool last_result;       // translated
    static bool result_ready;      // translated（translatedetc.translated）
    static HAL_Semaphore sem;      // translatedsafetranslated（translated）
    static HAL_BinarySemaphore *request_sem;  // translated（translated）
    static HAL_BinarySemaphore *result_sem;  // translated（translatedetc.translated）
public:
    static AA_Redsun_Fence *get_singleton() {
        return _singleton;
    }
    static uint16_t period_cnt;
    static uint32_t offset_addr;
    static uint8_t *fifo_read_buf;
    AA_Redsun_Fence(/* args */);
    ~AA_Redsun_Fence();
    int init() const;
    static bool is_data_available;
    uint16_t crc16_ibm(uint8_t *data, uint32_t length) const;
    bool isPointInsidePolygon(GPSPoint *polygon, const GPSPoint& point,uint16_t size) const;
    bool isPointInsideNoFlyZone(float lat,float lng,float alt, bool wait_for_result = false) const;
    bool isPointInSideRally(GPSPointAndDistance *point_rally,const GPSPoint& point,uint16_t size) const;
private:
    // translated：translated
    bool _isPointInsideNoFlyZone_impl(float lat, float lng, float alt) const;
public:
    float distance_between_two_points_simple(float lat_1, float lng_1, float lat_2, float lng_2) const;
    bool erase_sector(uint32_t page) const;
    bool check_fence_empty(void) const;
    bool fence_write(uint8_t *buf,uint32_t len,uint32_t offset) const;
    bool period_callback(void) const;
    int get_fence_file_size() const;
    uint16_t get_system_crc() const;
    void thread_ftp_write(void);
    AA_Redsun_Fence(bool create_thread);
//    static const struct AP_Param::GroupInfo var_info[];
// protected:
//     // configuration parameters
//     AP_Int8 _type[2];
//     AP_Int8 _navfilter;
};

namespace AP {
AA_Redsun_Fence &redsun_fence();
};

