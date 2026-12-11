# 核心代码地图

main只初始化平台、选择一种应用并服务循环。业务C/H按Modules职责共置。
底盘链：main → ChassisApp → Mission → Chassis_MoveCm → RouteRunner → Chassis_MoveConstant → Motor_SetFourRpm。
app拥有一次启动、接受计数及总锁停，mission拥有路线步骤；底层不携带比赛任务顺序。

| 目的 | 入口 |
| --- | --- |
| 改方向、厘米、速度 | Modules/app/mission.c的route_test_plan[] |
| 一次复位启动、接受计数、锁停 | Modules/app/chassis_app.c |
| 轮径、XY系数、加减速和时序 | Modules/chassis/chassis_config.h |
| 航向参数、IMU健康与保护 | Modules/chassis/chassis_heading.h/.c |
| 四轮混控 | Modules/chassis/chassis.c |
| 电机输出、引脚极性 | Modules/motor/motor.c、motor_board_config.h |
| IMU串口与解析 | Modules/imu/ |
| 结果串口输出 | Modules/app/chassis_telemetry.c/.h |
| 独立诊断 | Modules/bench/bench.c；Inc/main.h选档 |

扫码、屏幕、K230识别和本队机构待接入。团队分工、未来路径与PR流程见根目录CONTRIBUTING.md。
