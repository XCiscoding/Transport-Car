
#include "chassis_route_runner.h"
#include "chassis_config.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
volatile ChassisHeadingDiagnostics chassis_heading_diag;
volatile ImuMs901mDiagnostics imu_ms901m_diag;
uint32_t fake_gpio_delayed_readback;
GPIO_TypeDef fake_gpio[5]; TIM_TypeDef fake_tim[4]; RCC_TypeDef fake_rcc;
uint32_t fake_starts,fake_stops,fake_gpio_writes,fake_ug,fake_counter_resets,fake_primask;
static uint32_t clock_ms;
void TIM2_IRQHandler(void);void TIM3_IRQHandler(void);void TIM4_IRQHandler(void);void TIM5_IRQHandler(void);
/** Model monotonic time; keep heading health fixed to isolate PWM policy. */
uint32_t HAL_GetTick(void){return clock_ms;}
uint8_t ChassisHeading_ArmCurrent(void){return 1;}
uint8_t ChassisHeading_Compute(float *w){*w=0;return 1;}
void ChassisHeading_EndMotion(void){}
/** Feed real runner commands into the real motor batch path. */
uint8_t Chassis_MoveConstant(float x,float y,float w){return Motor_SetFourRpm(y+x+w,y-x-w,y-x+w,y+x-w)==HAL_OK;}
void Chassis_Stop(void){Motor_StopAll();}
/** Model only 1MHz natural rollover; exclude electrical re-enable edges. */
static void tick(void){
 void (*irq[4])(void)={TIM2_IRQHandler,TIM3_IRQHandler,TIM4_IRQHandler,TIM5_IRQHandler};
 for(int i=0;i<4;i++)if(fake_tim[i].CR1&1U){
  fake_tim[i].CNT+=10000U;
  while((fake_tim[i].CR1&1U)&&fake_tim[i].CNT>fake_tim[i].ARR){
   fake_tim[i].CNT-=fake_tim[i].ARR+1U;fake_tim[i].SR|=1U;irq[i]();
  }
 }
 clock_ms+=10;ChassisRouteRunner_Service();
}
/** Run the unchanged Y20cm/25RPM leg to a bounded terminal state. */
int main(int argc,char **argv){
 assert(Motor_Init()==HAL_OK);imu_ms901m_diag.zero_ready=1;
 assert(argc==2);
 ChassisRouteSegment s={CHASSIS_ROUTE_Y_POSITIVE,20,25};
 if(strcmp(argv[1],"x")==0)s.direction=CHASSIS_ROUTE_X_POSITIVE;
 if(strcmp(argv[1],"negative")==0)s.direction=CHASSIS_ROUTE_Y_NEGATIVE;
 if(strcmp(argv[1],"short")==0)s.distance_cm=1;
 assert(ChassisRouteRunner_Init(&s));
 for(int i=0;i<2000&&!ChassisRouteRunner_IsFinished();i++)tick();
 assert(ChassisRouteRunner_IsFinished());
 assert(ChassisRouteRunner_IsComplete());
 assert(chassis_route_runner_diag.commanded_speed_rpm==0.0f);
 assert(clock_ms-chassis_route_runner_diag.output_zero_ms>=CHASSIS_ROUTE_OUTPUT_SETTLE_MS);
 for(int i=0;i<4;i++)assert(fake_tim[i].CR1==0U && fake_tim[i].CCER==0U);
 printf("stop_reason=%lu completed=%lu target=%lu progress=%ld peak=%.2f end_ms=%lu starts=%lu\n",(unsigned long)chassis_route_runner_diag.stop_reason,(unsigned long)chassis_route_runner_diag.completed,(unsigned long)chassis_route_runner_diag.target_steps,(long)chassis_route_runner_diag.progress_steps,(double)chassis_route_runner_diag.peak_speed_rpm,(unsigned long)clock_ms,(unsigned long)fake_starts);
 return 0;
}

#include "chassis_telemetry.h"
void ChassisTelemetry_Report(const ChassisTelemetrySegment *segment) {(void)segment;}
