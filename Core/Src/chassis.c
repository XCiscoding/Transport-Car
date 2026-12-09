#include "chassis.h"
#include "motor.h"
#include <math.h>

/**
 * @brief 返回浮点数绝对值，供四轮RPM限幅计算使用。
 * @param value 输入值。
 * @return value的非负绝对值。
 */
static float Chassis_Abs(float value)
{
    return (value >= 0.0f) ? value : -value;
}

/**
 * @brief 把路线基础XY、视觉X轴附加量和航向W混合为直脉冲M1—M4轮速。
 *
 * 路线层始终可以给出基础X/Y平移；视觉层只允许贡献delta_vx；IMU方向环只
 * 贡献w。四轮公式来自已采用供体的M1=左前、M2=右前、M3=左后、M4=右后
 * 布局。超限时按同一比例缩放全部轮速，避免单轮裁剪改变运动方向。
 */
uint8_t Chassis_ComputeDirectWheelRpm(float route_vx, float route_vy,
                                      float vision_delta_vx, float heading_w,
                                      ChassisDirectWheelRpm *wheel_rpm)
{
    float x;
    float max_abs;
    float ratio;

    if ((wheel_rpm == 0) || !isfinite(route_vx) || !isfinite(route_vy) ||
        !isfinite(vision_delta_vx) || !isfinite(heading_w)) {
        return 0U;
    }

    x = CHASSIS_DIRECT_X_INPUT_POLARITY * (route_vx + vision_delta_vx);
    wheel_rpm->motor1_rpm = route_vy + x + heading_w;
    wheel_rpm->motor2_rpm = route_vy - x - heading_w;
    wheel_rpm->motor3_rpm = route_vy - x + heading_w;
    wheel_rpm->motor4_rpm = route_vy + x - heading_w;

    max_abs = Chassis_Abs(wheel_rpm->motor1_rpm);
    if (Chassis_Abs(wheel_rpm->motor2_rpm) > max_abs)
        max_abs = Chassis_Abs(wheel_rpm->motor2_rpm);
    if (Chassis_Abs(wheel_rpm->motor3_rpm) > max_abs)
        max_abs = Chassis_Abs(wheel_rpm->motor3_rpm);
    if (Chassis_Abs(wheel_rpm->motor4_rpm) > max_abs)
        max_abs = Chassis_Abs(wheel_rpm->motor4_rpm);

    if (max_abs > CHASSIS_DIRECT_MAX_WHEEL_RPM) {
        ratio = CHASSIS_DIRECT_MAX_WHEEL_RPM / max_abs;
        wheel_rpm->motor1_rpm *= ratio;
        wheel_rpm->motor2_rpm *= ratio;
        wheel_rpm->motor3_rpm *= ratio;
        wheel_rpm->motor4_rpm *= ratio;
    }
    return 1U;
}

/**
 * @brief Stop the selected backend and converge every caller on a safe output state.
 */
void Chassis_Stop(void)
{
    Motor_StopAll();
}

/**
 * @brief Initialize chassis-owned state without creating a motion command.
 */
void Chassis_Init(void)
{
    Chassis_Stop();
}

/**
 * @brief Mix and immediately submit one constant-speed chassis update.
 *
 * This function intentionally owns no ramp, delay or duration.  The profile
 * state machine must call it only after a fresh heading update and must call
 * Chassis_Stop() on completion or any fault.
 */
uint8_t Chassis_ApplyCommand(float route_vx, float route_vy,
                             float vision_delta_vx, float heading_w)
{
    ChassisDirectWheelRpm wheel_rpm;

    if (!Chassis_ComputeDirectWheelRpm(route_vx, route_vy,
                                       vision_delta_vx, heading_w,
                                       &wheel_rpm)) {
        Chassis_Stop();
        return 0U;
    }
    if (Motor_SetFourRpm(wheel_rpm.motor1_rpm,
                         wheel_rpm.motor2_rpm,
                         wheel_rpm.motor3_rpm,
                         wheel_rpm.motor4_rpm) != HAL_OK) {
        Chassis_Stop();
        return 0U;
    }
    return 1U;

}

/**
 * @brief Submit the donor-compatible constant-speed path without vision input.
 *
 * Keeping this small wrapper makes the selected motion semantics explicit at
 * the application call site: constant translation plus heading correction,
 * never the retained sinusoidal acceleration path.
 */
uint8_t Chassis_MoveConstant(float vx, float vy, float heading_w)
{
    return Chassis_ApplyCommand(vx, vy, 0.0f, heading_w);
}

