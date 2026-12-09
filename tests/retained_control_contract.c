#include "chassis.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"
#include <assert.h>
#include <math.h>
#include <string.h>
volatile ImuMs901mDiagnostics imu_ms901m_diag;
static uint32_t now_ms=100,stops,submissions;
static uint8_t reject_motor;
static float wheels[4];
/** Replace hardware only; run the actual chassis, heading and PID code. */
uint32_t HAL_GetTick(void){return now_ms;}
void Motor_StopAll(void){stops++;}
HAL_StatusTypeDef Motor_SetFourRpm(float a,float b,float c,float d){submissions++;wheels[0]=a;wheels[1]=b;wheels[2]=c;wheels[3]=d;return reject_motor?HAL_ERROR:HAL_OK;}
uint8_t ImuMs901m_IsFresh(const ImuMs901mSnapshot *s,uint32_t t){return s->angle_frames && t-s->last_angle_ms<=IMU_MS901M_FRESH_MS;}
int32_t ImuMs901m_AngleDifference(int32_t a,int32_t b){int32_t d=a-b;while(d>1800)d-=3600;while(d< -1800)d+=3600;return d;}
/** Check mixer polarity, proportional saturation, invalid data and output failure. */
static void mixer(void){
 ChassisDirectWheelRpm w;
 assert(Chassis_ComputeDirectWheelRpm(25,0,0,0,&w));assert(w.motor1_rpm==25 && w.motor2_rpm==-25 && w.motor3_rpm==-25 && w.motor4_rpm==25);
 assert(Chassis_ComputeDirectWheelRpm(0,25,0,0,&w));assert(w.motor1_rpm==25 && w.motor2_rpm==25 && w.motor3_rpm==25 && w.motor4_rpm==25);
 assert(Chassis_ComputeDirectWheelRpm(100,100,0,0,&w));assert(fabsf(w.motor1_rpm-120)<0.001f && w.motor2_rpm==0 && w.motor3_rpm==0 && fabsf(w.motor4_rpm-120)<0.001f);
 assert(Chassis_MoveConstant(25,0,0));assert(submissions==1 && wheels[0]==25 && wheels[1]==-25);
 assert(!Chassis_ApplyCommand(NAN,0,0,0));assert(stops==1 && submissions==1);
 reject_motor=1;assert(!Chassis_MoveConstant(25,0,0));assert(stops==2 && submissions==2);
}
/** Check frozen HOLD values, first-yaw retention and fault latch semantics. */
static void hold(const char *which){
 float w;memset((void*)&imu_ms901m_diag,0,sizeof(imu_ms901m_diag));
 imu_ms901m_diag.zero_ready=1;imu_ms901m_diag.data.angle_frames=1;imu_ms901m_diag.data.last_angle_ms=now_ms;imu_ms901m_diag.data.yaw_tenths=100;
 ChassisHeading_Init();assert(ChassisHeading_ArmCurrent());
 if(!strcmp(which,"stale")){now_ms=201;assert(!ChassisHeading_Compute(&w));assert(chassis_heading_diag.fault==HEADING_STALE);}
 else if(!strcmp(which,"gap")){assert(ChassisHeading_Compute(&w));now_ms+=21;imu_ms901m_diag.data.last_angle_ms=now_ms;assert(!ChassisHeading_Compute(&w));assert(chassis_heading_diag.fault==HEADING_SCHEDULE);}
 else if(!strcmp(which,"error")){imu_ms901m_diag.data.yaw_tenths=510;assert(!ChassisHeading_Compute(&w));assert(chassis_heading_diag.fault==HEADING_EXCESS_ERROR);}
 else {imu_ms901m_diag.data.yaw_tenths=110;assert(ChassisHeading_Compute(&w));assert(fabsf(w-1.2f)<0.001f);
  ChassisHeading_EndMotion();assert(chassis_heading_diag.target_yaw_tenths==100);now_ms+=10;imu_ms901m_diag.data.last_angle_ms=now_ms;imu_ms901m_diag.data.yaw_tenths=105;
  assert(ChassisHeading_ArmCurrent());assert(chassis_heading_diag.target_yaw_tenths==100);assert(ChassisHeading_Compute(&w));assert(w==0);
  ChassisHeading_EndMotion();now_ms+=10;imu_ms901m_diag.data.last_angle_ms=now_ms;imu_ms901m_diag.data.yaw_tenths=300;assert(ChassisHeading_Compute(&w));assert(w==15);return;}
 uint32_t fault=chassis_heading_diag.fault;now_ms++;imu_ms901m_diag.data.last_angle_ms=now_ms;imu_ms901m_diag.data.yaw_tenths=100;assert(!ChassisHeading_ArmCurrent());assert(chassis_heading_diag.fault==fault);
}
/** Use separate processes so every test starts from static cold-boot state. */
int main(int argc,char **argv){assert(argc==2);if(!strcmp(argv[1],"mixer"))mixer();else hold(argv[1]);return 0;}
