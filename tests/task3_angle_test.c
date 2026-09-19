#include "task3_angle.h"
#include "balance_profile.h"
#include <stdlib.h>
#define CHECK(x) do { if(!(x)) return __LINE__; } while(0)
#define NEAR(x,y) (fabsf((x)-(y))<0.001f)

/* Illustrative proportional actuator, not a ball/beam model or an accuracy
 * prediction. Check feedforward reduces the ramp lag of the nominal actuator. */
static float ramp_error(float gain)
{
    Task3Angle s={0};float position=20, target=20, sum=0;int running=0;
    Task3Angle_Feedforward(&s,target,0,1,gain);
    for(unsigned i=1;i<=30;i++) {
        target+=1.4f;
        float ff=Task3Angle_Feedforward(&s,target,i*20,1,gain);
        float error=target-position;
        if(i>=10) sum+=fabsf(error);
        int32_t drive=Task3Angle_Frequency(error,ff,running);
        running=drive!=0;
        position+=(float)drive*.117f*.020f;
    }
    return sum/21;
}

int task_test(void)
{
    Task3Angle s={0};
    CHECK(Task3Angle_Feedforward(&s,20,100,1,.2f)==0);
    float ff=Task3Angle_Feedforward(&s,21.4f,120,1,.2f);
    CHECK(NEAR(s.rate,70.0f/3) && ff>0);
    CHECK(NEAR(Task3Angle_Feedforward(&s,21.4f,140,0,.2f),ff));
    ff=Task3Angle_Feedforward(&s,24.2f,160,1,.2f);
    CHECK(NEAR(s.rate,46.666667f));
    ff=Task3Angle_Feedforward(&s,22.8f,180,1,.2f);
    CHECK(ff<0 && NEAR(s.rate,-70.0f/3));
    CHECK(Task3Angle_Feedforward(&s,22.8f,200,1,.2f)==0);
    Task3Angle_Feedforward(&s,24.2f,220,1,.2f);
    CHECK(Task3Angle_Feedforward(&s,24.2f,321,0,.2f)==0 && !s.initialized);
    CHECK(Task3Angle_Feedforward(&s,30,340,1,.2f)==0);
    CHECK(Task3Angle_Feedforward(&s,31.4f,340,1,.2f)==0);
    CHECK(Task3Angle_Feedforward(&s,31.4f,360,1,0)==0);
    CHECK(Task3Angle_Feedforward(&s,NAN,380,1,.2f)==0 && !s.initialized);
    CHECK(Task3Angle_LimitGain(NAN)==0 && Task3Angle_LimitGain(-1)==0);
    CHECK(Task3Angle_LimitGain(1)==.5f);
    CHECK(Task3Angle_Frequency(NAN,0,1)==0 && Task3Angle_Frequency(0,INFINITY,1)==0);
    Task3Angle_Reset(&s);
    Task3Angle_Feedforward(&s,20,0xfffffff5U,1,.2f);
    ff=Task3Angle_Feedforward(&s,21.4f,9,1,.2f);
    CHECK(NEAR(s.rate,70.0f/3) && ff>0);
    for(unsigned i=1;i<50;i++) {
        ff=Task3Angle_Feedforward(&s,21.4f+i*1.4f,9+i*20,1,.2f);
        CHECK(ff<=120.0f/160 && s.rate<=70);
    }
    CHECK(fabsf(ff-119.65812f/160)<.001f);
    Task3Angle_Reset(&s); CHECK(!s.initialized && s.ff_deg==0);

    for(int running=0;running<=1;running++) {
        for(int i=-4000;i<=4000;i++) {
            float error=(float)i/100;
            int32_t expected=fabsf(error)<=(running?.3f:1.0f) ? 0 :
                (int32_t)Profile_AngleFrequency(error)*(error>0?1:-1);
            CHECK(Task3Angle_Frequency(error,0,running)==expected);
            for(int sign=-1;sign<=1;sign+=2) {
                int32_t drive=Task3Angle_Frequency(error,sign*1.875f,running);
                CHECK(abs(drive)<=2200);
                if(fabsf(error)<=30) CHECK(abs(drive)<=800);
                if(drive) CHECK(abs(drive)>=200 && abs(drive)%50==0);
                CHECK(drive==-Task3Angle_Frequency(-error,-sign*1.875f,running));
            }
        }
    }
    CHECK(Task3Angle_Frequency(30,1.875f,1)==800); /* FF cannot trigger recovery */
    CHECK(Task3Angle_Frequency(31,-1.875f,1)==2200);
    CHECK(Task3Angle_Frequency(-31,1.875f,1)==-2200);
    CHECK(Task3Angle_Frequency(.2f,0,1)==0);
    CHECK(Task3Angle_Frequency(.8f,0,0)==0);
    CHECK(ramp_error(.5f)<ramp_error(0)*.8f);
    return 0;
}
