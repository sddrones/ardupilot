#include "AA_Redsun_Temperature.h"
#include "../../libraries/AP_Baro/AP_Baro.h"

extern AP_Baro& baro = AP::baro();
extern const AP_HAL::HAL& hal;
AA_Redsun_Temperature::AA_Redsun_Temperature(float temp,float p,float i,float d)
{
    Kp = p;//1;
	Ki = i;//0.01;
	Kd = d;//0;
    SetTemperature = temp;
    cnt_50hz = 0;
    outpwm = 0;
}

float AA_Redsun_Temperature::PID_LocT(float ActualValue)
{
    float PIDLoc;
    Ek = SetTemperature - ActualValue;
    LocSum += Ek;                         //Accumulated error
    if(LocSum > 50)//Limit accumulated error to within 5 degrees
    {
        LocSum = 50;
    }
    if(LocSum < -50)
    {
        LocSum = -50;
    }
 //PWM resolution is 50, control period is 1 second, start acting within 5 degrees:Kp:20 Ek:5 Ki:1 Kd:1
    PIDLoc = Kp * Ek + (Ki * LocSum) + Kd * (Ek - Ek1);

    Ek1 = Ek;  
    return PIDLoc;
}

/*This call rate must be 50 Hz */
void AA_Redsun_Temperature::Sim_PWM_out(uint8_t dutycycle)
{
    if(++cnt_50hz > 49)
    {
        cnt_50hz = 0;
    }
    if(dutycycle > cnt_50hz)
    {
        //out1;
        hal.gpio->write(4,1);
    }else
    {
        //out0;
        hal.gpio->write(4,0);
    }
}

int AA_Redsun_Temperature::Period_callback()
{
    float out,temp;
    if(cnt_50hz == 0)
    {//Run once per second
        temp = baro.get_temperature(0);
        out = PID_LocT(temp);
        if(out > 0)
        {
            if(out > 50)
            {
                out = 50;
            }
            outpwm = (uint8_t)out;
        }else
        {
            outpwm = 0;
        }
    }
   
    Sim_PWM_out(outpwm);
    return 0;
}

AA_Redsun_Temperature::~AA_Redsun_Temperature()
{
    //out0
    hal.gpio->write(4,0);
}