#ifndef CHASSIS_CONFIG_H
#define CHASSIS_CONFIG_H

/*
 * 底盘常用标定参数集中入口。
 * CAL是calibration（校准）的缩写；1.0表示不修正。每轮调试只修改一种
 * 参数：轮径/传动结构、X或Y距离校准、路线速度上限。
 */
/* 100 mm轮组；X/Y系数仍为旧车候选，首轮固定并记录，待本车重复测量后分别修正。 */
#define CHASSIS_WHEEL_DIAMETER_MM          100.0f
#define CHASSIS_MOTOR_TO_WHEEL_RATIO        1.0f
#define CHASSIS_X_CAL                        0.922f
#define CHASSIS_Y_CAL                        0.90f
#define CHASSIS_ROUTE_MAX_SPEED_RPM        120.0f

/* 单段调试命令：恰有一个轴的速度非零，目标距离为正整数厘米。 */
#define CHASSIS_SINGLE_SEGMENT_X_RPM          0
#define CHASSIS_SINGLE_SEGMENT_Y_RPM         25
#define CHASSIS_SINGLE_SEGMENT_DISTANCE_CM   10U

/* 厘米路线安全时序；具体X/Y速度和距离由任务层函数调用给出。 */
#define CHASSIS_ROUTE_STABILIZE_MS               3000U
#define CHASSIS_ROUTE_START_TIMEOUT_MS            5000U
#define CHASSIS_ROUTE_RUN_TIMEOUT_MARGIN_MS       2000U
/* 运动过程只由路线运行器拥有；电机层不理解距离、加速度或PID。
 * 加减速度单位RPM/s，速度为车轮等效RPM。末段低速用于跨过STEP量化间隙，
 * 达到目标后继续以同一减速度收至零；实际微小越程留在progress_cm中。 */
#define CHASSIS_ROUTE_ACCEL_RPM_PER_S             40.0f
#define CHASSIS_ROUTE_DECEL_RPM_PER_S             40.0f
#define CHASSIS_ROUTE_FINISH_SPEED_RPM             1.0f
#define CHASSIS_ROUTE_COMMAND_PERIOD_MS             10U
#define CHASSIS_ROUTE_OUTPUT_SETTLE_MS              200U
/* 两段之间的启动稳定窗口沿用3000 ms；仅说明程序等待，不认证实车停稳。 */

#endif /* CHASSIS_CONFIG_H */
