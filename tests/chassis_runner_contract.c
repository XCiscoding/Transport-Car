#include "chassis_route_runner.h"
#include "chassis_config.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

volatile ChassisHeadingDiagnostics chassis_heading_diag;
volatile ImuMs901mDiagnostics imu_ms901m_diag;
static uint32_t clock_ms;
static float rpm[4], position[4];
static float previous_speed, largest_drop, largest_rise, speed_before_stop;
static int healthy = 1, submit_ok = 1, advance = 1, saw_brake;

/** @brief 可控单调时钟，不访问MCU。 */
uint32_t HAL_GetTick(void) { return clock_ms; }
/** @brief 模拟传感器已建零。 */
uint8_t ChassisHeading_ArmCurrent(void) { return healthy; }
/** @brief 模拟航向健康检查，运动算法仍执行真实运行器。 */
uint8_t ChassisHeading_Compute(float *w) { *w=0.0f; return healthy; }
/** @brief 模拟控制器结束，不更改里程。 */
void ChassisHeading_EndMotion(void) { }
/** @brief 保存运行器实际提交的速度；模拟轮速积分只用于软件行为验证。 */
uint8_t Chassis_MoveConstant(float x, float y, float w)
{
    float speed = fabsf(x)+fabsf(y);
    float change = speed-previous_speed;
    if (change > largest_rise) largest_rise=change;
    if (-change > largest_drop) largest_drop=-change;
    previous_speed=speed;
    rpm[0]=y+x+w; rpm[1]=y-x-w; rpm[2]=y-x+w; rpm[3]=y+x-w;
    return submit_ok;
}
/** @brief 模拟保护停止，并检查正常结束前速度确已收至零。 */
void Chassis_Stop(void)
{
    speed_before_stop=previous_speed;
    previous_speed=0.0f;
    for (int i=0;i<4;i++) rpm[i]=0.0f;
}
/** @brief 一次性返回模拟STEP计数。 */
void Motor_GetSignedStepSnapshot(int32_t steps[MOTOR_ID_COUNT])
{ for(int i=0;i<4;i++) steps[i]=(int32_t)floorf(position[i]+0.5f); }
/** @brief 段内里程重置。 */
void Motor_ResetStepCount(MotorId id) { position[id]=0.0f; }
/** @brief 本试验按投影总距离结束，不使用单轮限位。 */
void Motor_SetStepLimit(MotorId id,uint32_t limit) { (void)id;(void)limit; }

/** @brief 每10ms积分一次轮速并推进真实状态机。 */
static void tick(void)
{
    clock_ms+=10U;
    if (advance) for(int i=0;i<4;i++) position[i]+=rpm[i]*(float)MOTOR_STEPS_PER_REV/6000.0f;
    ChassisRouteRunner_Service();
    if(chassis_route_runner_diag.state==CHASSIS_ROUTE_RUNNER_DECELERATE) saw_brake=1;
}
/** @brief 驱动单段至有限终态，防止无限逼近或无进度卡死。 */
static void finish(void)
{
    for(int i=0;i<4000 && !ChassisRouteRunner_IsFinished();i++) tick();
    assert(ChassisRouteRunner_IsFinished());
}
/** @brief 检查速度约束、终态、误差与静置顺序。 */
static void assert_normal(float distance)
{
    assert(ChassisRouteRunner_IsComplete());
    assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_COMPLETE);
    assert(chassis_route_runner_diag.commanded_speed_rpm==0.0f);
    assert(speed_before_stop==0.0f);
    assert(largest_rise<=0.401f && largest_drop<=0.401f);
    assert(chassis_route_runner_diag.progress_cm>=distance-0.03f);
    assert(chassis_route_runner_diag.progress_cm<distance+0.1f);
    assert(clock_ms-chassis_route_runner_diag.output_zero_ms>=CHASSIS_ROUTE_OUTPUT_SETTLE_MS);
    assert(saw_brake);
}
/** @brief 各案例独立进程运行，直接测试真实运行器而非源码字符串。 */
int main(int argc,char **argv)
{
    ChassisRouteSegment segment={CHASSIS_ROUTE_Y_POSITIVE,20.0f,25.0f};
    assert(argc==2);
    imu_ms901m_diag.zero_ready=1U;
    if(strcmp(argv[1],"invalid")==0) {
        segment.speed_rpm=NAN;
        assert(!ChassisRouteRunner_Init(&segment));
        assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_INVALID_ARGUMENT);
        assert(chassis_route_runner_diag.resolve_status==CHASSIS_ROUTE_RESOLVE_INVALID_SPEED);
        return 0;
    }
    if(strcmp(argv[1],"short")==0) segment.distance_cm=1.0f;
    if(strcmp(argv[1],"negative")==0) segment.direction=CHASSIS_ROUTE_Y_NEGATIVE;
    if(strcmp(argv[1],"xnegative")==0) segment.direction=CHASSIS_ROUTE_X_NEGATIVE;
    assert(ChassisRouteRunner_Init(&segment));
    if(strcmp(argv[1],"busy")==0) {
        assert(!ChassisRouteRunner_Init(&segment));
        assert(chassis_route_last_reject_reason==CHASSIS_ROUTE_STOP_BUSY);
        assert(chassis_route_runner_diag.target_distance_cm==20.0f);
    }
    if(strcmp(argv[1],"imu")==0) imu_ms901m_diag.zero_ready=0U;
    if(strcmp(argv[1],"timeout")==0) advance=0;
    if(strcmp(argv[1],"fault")==0) {
        while(chassis_route_runner_diag.commanded_speed_rpm<5.0f) tick();
        healthy=0;
        tick();
        assert(ChassisRouteRunner_IsFinished() && !ChassisRouteRunner_IsComplete());
        assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_HEADING_FAULT);
        return 0;
    }
    if(strcmp(argv[1],"submit")==0) submit_ok=0;
    finish();
    if(strcmp(argv[1],"imu")==0) assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_IMU_NOT_READY);
    else if(strcmp(argv[1],"timeout")==0) assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_TIMEOUT);
    else if(strcmp(argv[1],"submit")==0) assert(chassis_route_runner_diag.stop_reason==CHASSIS_ROUTE_STOP_MOTOR_SUBMIT);
    else {
        assert_normal(segment.distance_cm);
        if(strcmp(argv[1],"short")==0) assert(chassis_route_runner_diag.peak_speed_rpm<25.0f);
        if(strcmp(argv[1],"normal")==0) {
            ChassisRouteRunnerDiagnostics first=chassis_route_history[0];
            segment.direction=CHASSIS_ROUTE_X_POSITIVE;
            assert(ChassisRouteRunner_Init(&segment));
            finish();
            assert_normal(20.0f);
            assert(chassis_route_history_count==2U);
            assert(chassis_route_history[0].direction==CHASSIS_ROUTE_Y_POSITIVE);
            assert(chassis_route_history[1].direction==CHASSIS_ROUTE_X_POSITIVE);
            assert(chassis_route_history[0].progress_cm==first.progress_cm);
            /* A third leg failing before start must not reuse second-leg STEP. */
            imu_ms901m_diag.zero_ready=0U;
            assert(ChassisRouteRunner_Init(&segment));
            finish();
            assert(!ChassisRouteRunner_IsComplete());
            assert(chassis_route_history_count==3U);
        }
    }
    uint32_t saved_count=chassis_route_history_count;
    tick(); tick();
    assert(chassis_route_history_count==saved_count);
    printf("PASS %s\n",argv[1]);
    return 0;
}

#include "chassis_telemetry.h"
void ChassisTelemetry_Report(const ChassisTelemetrySegment *segment) {
    assert(segment->target_steps>0U && segment->distance_mm>0U);
    assert(segment->xcal_ppm==850000U && segment->ycal_ppm==900000U);
    assert(segment->completed==(segment->stop_reason==CHASSIS_ROUTE_STOP_COMPLETE));
    for(int i=0;i<4;i++) {
        assert(rpm[i]==0.0f); /* Capture is after stop, never while output continues. */
        if(!chassis_route_runner_diag.run_started_ms) assert(segment->steps[i]==0);
    }
}
