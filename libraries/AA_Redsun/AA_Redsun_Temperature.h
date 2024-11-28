
#pragma once

#include <RC_Channel/RC_Channel.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/Device.h>
#include <AP_HAL/utility/OwnPtr.h>

#include <AP_HAL/Semaphores.h>

class AA_Redsun_Temperature
{
private:
    /* data */
    float Kp;                       //Proportional coefficientProportional
    float Ki;                       //Integral coefficientIntegral
    float Kd;                       //Derivative coefficientDerivative
    float Ek;                       //Current error
    float Ek1;                      //Previous error e(k-1)
    float Ek2;                      //Error before previous e(k-2)
    float LocSum;                   //Accumulated integral position
    float PID_LocT(float ActualValue);
    uint16_t cnt_50hz;
    uint8_t outpwm;
public:
    float SetTemperature;//Set temperature
    void Sim_PWM_out(uint8_t dutycycle);
    AA_Redsun_Temperature(float temp,float p,float i,float d);
    int Period_callback();
    ~AA_Redsun_Temperature();
};


