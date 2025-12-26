#include "Copter.h"

#ifdef USERHOOK_INIT
void Copter::userhook_init()
{
    // put your initialisation code here
    // this will be called once at start-up
}
#endif

#ifdef USERHOOK_FASTLOOP
void Copter::userhook_FastLoop()
{
    // put your 100Hz code here
}
#endif

#ifdef USERHOOK_50HZLOOP
AA_Redsun_AT32Serial *redsun_AT32Serial;
AA_Redsun_Temperature *redsun_Temperature;
#if REDSUN_FENCE_ENABLED
const AA_Redsun_Fence &redsun_fence = AP::redsun_fence();
#endif
uint8_t isinit = 0;
uint16_t cnt_50hz = 0;

#if RGB_LED_WS2812
void ws2812_1bit(uint32_t hh,uint32_t ll)
{
    uint32_t h,l;
	uint32_t *GPIOB_BSRR = (uint32_t *)(0x40000000UL + 0X20000L + 0X400L + 4*6);
    for(h=hh;h>0;h--)
    {
        *GPIOB_BSRR = 1L<<2;
        //hal.gpio->write(2,1);
    }
    
    for(l=ll;l>0;l--)
    {
        *GPIOB_BSRR = (1L<<2) << 16;
        //hal.gpio->write(2,0);
    }
}

//Warning: this function disables interrupts for about 30 us
void ws2812(uint32_t rgb)
{
	int i=0;
    hal.scheduler->disable_interrupts_save();
	for(i=0;i<24;i++)
	{
		if(rgb & 1L<<23)
		{
			ws2812_1bit(16,8);//1
		}else
		{
			ws2812_1bit(8,16);//0
		}
		rgb<<=1;
	}
    hal.scheduler->restore_interrupts(nullptr);
}
#endif

void Copter::userhook_50Hz()
{
    float temp;
    
    // put your 50Hz code here
    if(isinit == 0)
    {
        isinit = 1;
        redsun_AT32Serial = new AA_Redsun_AT32Serial();
        redsun_AT32Serial->init();
        //hal.gpio->pinMode(1,HAL_GPIO_OUTPUT);
        float temperature,P,I,D;
        temperature = copter.g.Temperature_Ctrl_target_temperature;
        P = (float)copter.g.Temperature_Ctrl_P/1000;
        I = (float)copter.g.Temperature_Ctrl_I/1000;
        D = (float)copter.g.Temperature_Ctrl_D/1000;
        redsun_Temperature = new AA_Redsun_Temperature(temperature,P,I,D);
        #if REDSUN_FENCE_ENABLED
        if(redsun_fence.init() >= 0)
        {
            
        }else
        {
           
        }
        #endif
    }else
    {
        redsun_AT32Serial->get_airspeed(temp);
        if(cnt_50hz++ >= 50)
        {
            cnt_50hz = 0;
            #if RGB_LED_WS2812
            static uint8_t ws2812_sw = 0;
            switch(ws2812_sw)
            {
                default:
                case 1:ws2812(255L<<16);break;//green
                case 0:ws2812(255L<<8);break;//red
                case 2:ws2812(255L<<0);break;//blue
            }
            ws2812_sw = (ws2812_sw+1) % 3;
            #endif
        }
        redsun_Temperature->Period_callback();
        #if REDSUN_FENCE_ENABLED
        redsun_Fence.period_callback();
        #endif
        
        // Update LED parameter sending（automatically send five times at power-on）
        if (copter.redsun_LED != nullptr) {
            copter.redsun_LED->update();
        }
    }
    #if 0//CAN test. If CAN is not configured this can cause a crash and reset.
    AP_HAL::CANFrame canframe;
    const AP_HAL::CANFrame *canframe_tx = NULL;
    AP_HAL::CANIface::CanIOFlags canioflag;
    uint64_t time;
    if(hal.can[0] != nullptr)
    {
        bool read_sel,write_sel;
        hal.can[0]->select(read_sel,write_sel,canframe_tx,0);//wait 0
        if(read_sel)
        {
            if(hal.can[0]->receive(canframe,time,canioflag) >= 0)
            {
                #if RGB_LED_WS2812
                cnt_50hz = 0;
                ws2812(255L<<16);
                #endif
            }
        }
    }
    #endif
}
#endif

#ifdef USERHOOK_MEDIUMLOOP
void Copter::userhook_MediumLoop()
{
    // put your 10Hz code here
}
#endif

#ifdef USERHOOK_SLOWLOOP
void Copter::userhook_SlowLoop()
{
    // put your 3.3Hz code here
}
#endif

#ifdef USERHOOK_SUPERSLOWLOOP
void Copter::userhook_SuperSlowLoop()
{
    // put your 1Hz code here
}
#endif

#ifdef USERHOOK_AUXSWITCH
void Copter::userhook_auxSwitch1(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #1 handler here (CHx_OPT = 47)
}

void Copter::userhook_auxSwitch2(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #2 handler here (CHx_OPT = 48)
}

void Copter::userhook_auxSwitch3(const RC_Channel::AuxSwitchPos ch_flag)
{
    // put your aux switch #3 handler here (CHx_OPT = 49)
}
#endif
