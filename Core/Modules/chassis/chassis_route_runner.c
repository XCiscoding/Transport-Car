#include "chassis_route_runner.h"
#include "chassis.h"
#include "chassis_config.h"
#include "chassis_distance.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"
#include "motor_units.h"
#include <math.h>
#include "chassis_telemetry.h"

volatile ChassisRouteRunnerDiagnostics chassis_route_runner_diag;
volatile ChassisRouteRunnerDiagnostics chassis_route_history[CHASSIS_ROUTE_HISTORY_CAPACITY];
volatile uint32_t chassis_route_history_count;
volatile uint32_t chassis_route_last_reject_reason;
static ChassisRouteSegment route_segment;
static ChassisRouteResolvedSegment resolved_segment;
static uint8_t route_segment_present;

/** @brief 判断当前段已锁存终态；不把未初始化状态当成完成。 */
uint8_t ChassisRouteRunner_IsFinished(void)
{
    return chassis_route_runner_diag.state == CHASSIS_ROUTE_RUNNER_STOP_LATCHED;
}

/** @brief 返回软件完成，不包含地面停点或物理停稳的验收。 */
uint8_t ChassisRouteRunner_IsComplete(void)
{
    return ChassisRouteRunner_IsFinished() && chassis_route_runner_diag.completed;
}

/** @brief 全停并锁存最终快照；正常路径只在零速和静置后进入，故障立即进入。 */
static void ChassisRouteRunner_Stop(ChassisRouteStopReason reason)
{
    Chassis_Stop();
    ChassisHeading_EndMotion();
    chassis_route_runner_diag.last_heading_w_rpm = 0.0f;
    chassis_route_runner_diag.last_base_speed_scale = 0.0f;
    chassis_route_runner_diag.commanded_speed_rpm = 0.0f;
    chassis_route_runner_diag.stop_reason = (uint32_t)reason;
    chassis_route_runner_diag.completed = reason == CHASSIS_ROUTE_STOP_COMPLETE;
    chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_STOP_LATCHED;
    chassis_route_runner_diag.state_started_ms = HAL_GetTick();
    if (chassis_route_history_count < CHASSIS_ROUTE_HISTORY_CAPACITY)
        chassis_route_history[chassis_route_history_count++] = chassis_route_runner_diag;
    /* Snapshot stopped outputs before Mission resets the next segment's counters. */
    if (route_segment_present) {
        ChassisTelemetrySegment report = {0};
        report.direction = (uint32_t)route_segment.direction;
        report.distance_mm = (uint32_t)lroundf(route_segment.distance_cm * 10.0f);
        report.speed_rpm = (uint32_t)lroundf(route_segment.speed_rpm);
        report.xcal_ppm = (uint32_t)lroundf(CHASSIS_X_CAL * 1000000.0f);
        report.ycal_ppm = (uint32_t)lroundf(CHASSIS_Y_CAL * 1000000.0f);
        report.target_steps = resolved_segment.target_steps;
        report.progress_steps = chassis_route_runner_diag.progress_steps;
        /* A failure before this segment starts must not report prior-leg counters. */
        if (chassis_route_runner_diag.run_started_ms) Motor_GetSignedStepSnapshot(report.steps);
        report.stop_reason = (uint32_t)reason;
        report.completed = chassis_route_runner_diag.completed;
        report.elapsed_ms = chassis_route_runner_diag.run_started_ms
            ? HAL_GetTick() - chassis_route_runner_diag.run_started_ms : 0U;
        ChassisTelemetry_Report(&report);
    }

}

/** @brief 门面参数不合法时记录失败；若已有运动则仅拒绝新请求，不破坏当前段。 */
void ChassisRouteRunner_Reject(void)
{
    chassis_route_last_reject_reason = CHASSIS_ROUTE_STOP_INVALID_ARGUMENT;
    if (route_segment_present && !ChassisRouteRunner_IsFinished()) return;
    chassis_route_runner_diag = (ChassisRouteRunnerDiagnostics){0};
    chassis_route_runner_diag.resolve_status = CHASSIS_ROUTE_RESOLVE_INVALID_ARGUMENT;
    ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_INVALID_ARGUMENT);
}

/** @brief 从四轮同一时刻的脉冲投影计算估计行程，绝不当作实测距离。 */
static float ChassisRouteRunner_UpdateProgress(void)
{
    int32_t counts[MOTOR_ID_COUNT];
    ChassisWheelSteps wheels;
    float progress, steps_per_cm;
    Motor_GetSignedStepSnapshot(counts);
    wheels = (ChassisWheelSteps){(float)counts[0], (float)counts[1],
                                (float)counts[2], (float)counts[3]};
    progress = (float)resolved_segment.distance_sign *
        ChassisDistance_ProjectSteps(resolved_segment.step_projection, &wheels);
    steps_per_cm = ChassisDistance_StepsPerCm(resolved_segment.distance_axis);
    chassis_route_runner_diag.progress_steps = (int32_t)lroundf(progress);
    chassis_route_runner_diag.progress_cm = progress / steps_per_cm;
    chassis_route_runner_diag.remaining_cm = route_segment.distance_cm -
                                           chassis_route_runner_diag.progress_cm;
    return progress;
}

/** @brief 统一缩放平移与纠偏；减速不会改变两者比例，不在电机层制造曲线。 */
static uint8_t ChassisRouteRunner_Submit(float heading_w, float speed_rpm)
{
    float scale = speed_rpm / route_segment.speed_rpm;
    if (!Chassis_MoveConstant(resolved_segment.internal_vx_rpm * scale,
                             resolved_segment.internal_vy_rpm * scale,
                             heading_w * scale)) return 0U;
    chassis_route_runner_diag.commanded_speed_rpm = speed_rpm;
    chassis_route_runner_diag.last_base_speed_scale = scale;
    chassis_route_runner_diag.last_heading_w_rpm = heading_w * scale;
    if (speed_rpm > chassis_route_runner_diag.peak_speed_rpm)
        chassis_route_runner_diag.peak_speed_rpm = speed_rpm;
    chassis_route_runner_diag.command_submissions++;
    return 1U;
}

/** @brief 估算巡航时间并预留完整加减速时间；无进度仍由有限超时终止。 */
static uint32_t ChassisRouteRunner_ExpectedRunMs(void)
{
    float duration = (float)resolved_segment.target_steps * 60000.0f /
                     ((float)MOTOR_STEPS_PER_REV * route_segment.speed_rpm);
    duration += 1000.0f * route_segment.speed_rpm *
        (1.0f / CHASSIS_ROUTE_ACCEL_RPM_PER_S + 1.0f / CHASSIS_ROUTE_DECEL_RPM_PER_S);
    duration += CHASSIS_ROUTE_OUTPUT_SETTLE_MS;
    return (isfinite(duration) && duration >= 1.0f && duration < 4000000000.0f)
        ? (uint32_t)ceilf(duration) : 0U;
}

/** @brief 锁定本路线首次Yaw，清空段内计数，从零速开始，不发非零启动阶跃。 */
static void ChassisRouteRunner_Start(void)
{
    uint32_t index;
    float heading_w;
    if (!ChassisHeading_ArmCurrent()) {
        ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_HEADING_ARM);
        return;
    }
    if (!ChassisHeading_Compute(&heading_w)) {
        ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_HEADING_FAULT);
        return;
    }
    for (index = 0U; index < MOTOR_ID_COUNT; ++index) {
        Motor_ResetStepCount((MotorId)index);
        Motor_SetStepLimit((MotorId)index, 0U);
    }
    chassis_route_runner_diag.target_steps = resolved_segment.target_steps;
    chassis_route_runner_diag.expected_run_ms = ChassisRouteRunner_ExpectedRunMs();
    chassis_route_runner_diag.run_started_ms = HAL_GetTick();
    chassis_route_runner_diag.ramp_started_ms = HAL_GetTick();
    chassis_route_runner_diag.last_command_ms = HAL_GetTick();
    chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_START_RAMP;
    chassis_route_runner_diag.state_started_ms = HAL_GetTick();
    if (!ChassisRouteRunner_Submit(heading_w, 0.0f))
        ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_MOTOR_SUBMIT);
}

/** @brief 接受并复制合法单段；失败写出具体原因，忙时不覆盖当前运行的诊断。 */
uint8_t ChassisRouteRunner_Init(const ChassisRouteSegment *segment)
{
    ChassisRouteResolvedSegment candidate;
    ChassisRouteResolveStatus status;
    if (route_segment_present && !ChassisRouteRunner_IsFinished()) {
        chassis_route_last_reject_reason = CHASSIS_ROUTE_STOP_BUSY;
        return 0U;
    }
    status = ChassisRoute_ResolveSegment(segment, &candidate);
    chassis_route_runner_diag = (ChassisRouteRunnerDiagnostics){0};
    chassis_route_runner_diag.resolve_status = status;
    if (status != CHASSIS_ROUTE_RESOLVE_OK) {
        chassis_route_last_reject_reason = CHASSIS_ROUTE_STOP_INVALID_ARGUMENT;
        ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_INVALID_ARGUMENT);
        return 0U;
    }
    Chassis_Stop();
    ChassisHeading_EndMotion();
    resolved_segment = candidate;
    route_segment = *segment;
    route_segment_present = 1U;
    chassis_route_last_reject_reason = CHASSIS_ROUTE_STOP_NONE;
    chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_BOOT_SAFE;
    chassis_route_runner_diag.state_started_ms = HAL_GetTick();
    chassis_route_runner_diag.target_distance_cm = segment->distance_cm;
    chassis_route_runner_diag.remaining_cm = segment->distance_cm;
    chassis_route_runner_diag.direction = segment->direction;
    return 1U;
}

/**
 * @brief 以固定周期生成受加减速度约束的速度，按剩余STEP提前制动。
 * v^2=2as在STEP/RPM单位中得到v=sqrt(120*a*remaining_steps/steps_per_rev)。
 * 留出一个控制周期的行程余量；短段自然形成低峰值曲线。低速尾段避免
 * STEP量化导致无限逼近，到点后只把剩余低速收至零，越程仍如实计数。
 */
static void ChassisRouteRunner_UpdateSpeed(uint32_t now, float progress, float heading_w)
{
    float dt, speed, ceiling, remaining, reserve;
    uint32_t elapsed = now - chassis_route_runner_diag.last_command_ms;
    if (elapsed < CHASSIS_ROUTE_COMMAND_PERIOD_MS) return;
    dt = (float)elapsed / 1000.0f;
    speed = chassis_route_runner_diag.commanded_speed_rpm;
    remaining = (float)resolved_segment.target_steps - progress;
    if (remaining <= 0.0f || chassis_route_runner_diag.state == CHASSIS_ROUTE_RUNNER_FINISH_RAMP) {
        chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_FINISH_RAMP;
        ceiling = 0.0f;
    } else {
        reserve = speed * (float)MOTOR_STEPS_PER_REV / 60.0f * dt + 1.0f;
        ceiling = sqrtf(120.0f * CHASSIS_ROUTE_DECEL_RPM_PER_S *
                       fmaxf(0.0f, remaining - reserve) / (float)MOTOR_STEPS_PER_REV);
        ceiling = fminf(route_segment.speed_rpm,
                        fmaxf(CHASSIS_ROUTE_FINISH_SPEED_RPM, ceiling));
        if (ceiling < speed) chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_DECELERATE;
        else if (speed >= route_segment.speed_rpm)
            chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_RUN_ONCE;
    }
    if (speed < ceiling) speed = fminf(ceiling, speed + CHASSIS_ROUTE_ACCEL_RPM_PER_S * dt);
    else speed = fmaxf(ceiling, speed - CHASSIS_ROUTE_DECEL_RPM_PER_S * dt);
    if (!ChassisRouteRunner_Submit(heading_w, speed)) {
        ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_MOTOR_SUBMIT);
        return;
    }
    chassis_route_runner_diag.last_command_ms = now;
    if (speed == 0.0f && remaining <= 0.0f) {
        chassis_route_runner_diag.output_zero_ms = now;
        chassis_route_runner_diag.state_started_ms = now;
        chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_OUTPUT_SETTLE;
        ChassisHeading_EndMotion();
    }
}

/** @brief 推进单段；正常减速与故障立即停车分开，主循环不被延时阻塞。 */
void ChassisRouteRunner_Service(void)
{
    uint32_t now = HAL_GetTick();
    float heading_w, progress;
    switch ((ChassisRouteRunnerState)chassis_route_runner_diag.state) {
    case CHASSIS_ROUTE_RUNNER_BOOT_SAFE:
        Chassis_Stop();
        if (!route_segment_present) {
            ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_INVALID_ARGUMENT);
            break;
        }
        chassis_route_runner_diag.state_started_ms = now;
        chassis_route_runner_diag.state = CHASSIS_ROUTE_RUNNER_STABILIZE;
        break;
    case CHASSIS_ROUTE_RUNNER_STABILIZE:
        if (now - chassis_route_runner_diag.state_started_ms >= CHASSIS_ROUTE_START_TIMEOUT_MS)
            ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_IMU_NOT_READY);
        else if (now - chassis_route_runner_diag.state_started_ms >= CHASSIS_ROUTE_STABILIZE_MS &&
                 imu_ms901m_diag.zero_ready) ChassisRouteRunner_Start();
        break;
    case CHASSIS_ROUTE_RUNNER_START_RAMP:
    case CHASSIS_ROUTE_RUNNER_RUN_ONCE:
    case CHASSIS_ROUTE_RUNNER_DECELERATE:
    case CHASSIS_ROUTE_RUNNER_FINISH_RAMP:
        progress = ChassisRouteRunner_UpdateProgress();
        if (!chassis_route_runner_diag.expected_run_ms || now - chassis_route_runner_diag.run_started_ms >=
            chassis_route_runner_diag.expected_run_ms + CHASSIS_ROUTE_RUN_TIMEOUT_MARGIN_MS) {
            ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_TIMEOUT);
            break;
        }
        if (!ChassisHeading_Compute(&heading_w)) {
            ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_HEADING_FAULT);
            break;
        }
        ChassisRouteRunner_UpdateSpeed(now, progress, heading_w);
        break;
    case CHASSIS_ROUTE_RUNNER_OUTPUT_SETTLE:
        (void)ChassisRouteRunner_UpdateProgress();
        if (now - chassis_route_runner_diag.output_zero_ms >= CHASSIS_ROUTE_OUTPUT_SETTLE_MS)
            ChassisRouteRunner_Stop(CHASSIS_ROUTE_STOP_COMPLETE);
        break;
    case CHASSIS_ROUTE_RUNNER_STOP_LATCHED:
    default:
        break;
    }
}
