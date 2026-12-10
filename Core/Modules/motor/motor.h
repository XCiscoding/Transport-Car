#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f4xx_hal.h"
#include "motor_units.h"
#include <stdint.h>

/** 四路物理电机的稳定逻辑标识；数组下标不得直接泄漏给调用方。 */
typedef enum
{
  MOTOR_ID_1 = 0,
  MOTOR_ID_2,
  MOTOR_ID_3,
  MOTOR_ID_4,
  MOTOR_ID_COUNT
} MotorId;

/** 管脚采样只覆盖MCU端，不能证明连接器波形或驱动器响应。 */
typedef struct {
    uint32_t cr1, ccer, ccmr1, psc, arr, ccr1;
    uint32_t step_mode, step_af, enable_mode, enable_odr, enable_idr, step_idr;
} MotorOutputSnapshot;

/** 故障位：1=CEN关，2=CC1E关，4=非PWM1，8=STEP模式/AF错，
 * 16=EN非输出，32=EN请求或回读非高，64=ARR/CCR非法。停车保留首证据。 */
typedef struct {
    uint32_t start_count, sample_count, update_count;
    uint32_t step_high_samples, step_low_samples, fault_bits;
    MotorOutputSnapshot first_start, first_fault;
} MotorOutputDiagnostics;
extern volatile MotorOutputDiagnostics motor_output_diag[MOTOR_ID_COUNT];

/** @brief 只读采样运行通道；不控制电机、不修改定时器；由主循环调用。 */
void Motor_ServiceDiagnostics(void);

/**
 * @brief 初始化四路STEP定时器与DIR/EN GPIO，并保持全部电机失能。
 * @return HAL_OK表示四路均初始化完成；任一路失败均返回HAL_ERROR。
 */
HAL_StatusTypeDef Motor_Init(void);

/**
 * @brief 设置单路电机转速；正负号表示两个相反方向，0 RPM立即失能该路。
 * @param motor 电机标识。
 * @param rpm 目标转速。
 * @return HAL_OK表示命令已提交；参数无效或定时器启动失败返回HAL_ERROR。
 */
HAL_StatusTypeDef Motor_SetRpm(MotorId motor, float rpm);

/**
 * @brief 批量更新四路RPM；同向运行通道连续更新ARR/CCR，不重启PWM。
 * @param motor1_rpm 至 motor4_rpm 有符号RPM；零速停止并失能对应通道。
 * @return 参数非有限数、带速反转或启动失败时全停并返回HAL_ERROR。
 * @note 只有新启动通道分批预置、启动和使能。反转必须先经过零速。
 * 加减速由运动运行器决定，本层不依赖路线、距离、PID或试验数据。
 */
HAL_StatusTypeDef Motor_SetFourRpm(float motor1_rpm,
                                   float motor2_rpm,
                                   float motor3_rpm,
                                   float motor4_rpm);

/**
 * @brief 停止并失能指定电机。
 * @param motor 电机标识；无效标识不产生硬件动作。
 */
void Motor_Stop(MotorId motor);

/**
 * @brief 立即停止PWM并失能全部四路电机。
 *
 * 这是初始化失败、控制故障、运动超时和正常结束共享的唯一执行器安全出口。
 * 函数不会安排减速曲线，也不会自动恢复或重新启动。
 */
void Motor_StopAll(void);

/**
 * @brief 清零指定电机由定时器更新中断累计的STEP计数。
 * @param motor 电机标识；无效标识不改变计数。
 */
void Motor_ResetStepCount(MotorId motor);

/**
 * @brief 设置指定电机的自动停机脉冲上限，0表示不按计数自动停机。
 * @param motor 电机标识。
 * @param step_limit STEP上升沿计数上限。
 */
void Motor_SetStepLimit(MotorId motor, uint32_t step_limit);

/**
 * @brief 原子读取指定电机的STEP计数。
 * @param motor 电机标识。
 * @return 当前计数；无效标识返回0。
 */
uint32_t Motor_GetStepCount(MotorId motor);

/**
 * @brief 原子读取带当前命令方向符号的累计STEP计数。
 * @return 正RPM累计为正、负RPM累计为负；无效标识返回0。
 *
 * 该值只表达电机执行层实际提交的DIR符号，不解释车体X/Y方向。
 */
int32_t Motor_GetSignedStepCount(MotorId motor);

/** @brief 原子读取四轮有符号STEP快照；不等于车轮或地面实际反馈。 */
void Motor_GetSignedStepSnapshot(int32_t steps[MOTOR_ID_COUNT]);

#endif /* MOTOR_H */
