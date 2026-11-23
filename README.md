# Transport-Car

工创赛智能搬运车团队仓库。当前已接入 STM32F407 四轮麦克纳姆底盘固件。

| 分支 | 用途 |
| --- | --- |
| [`main`](https://github.com/XCiscoding/Transport-Car/tree/main) | 团队入口、构建说明和模块状态 |
| [`chassis`](https://github.com/XCiscoding/Transport-Car/tree/chassis) | 独立可构建的底盘工程、源码和测试 |

视觉和机械臂等模块在有可交付代码后再建分支，并补上入口、构建方式和验证状态。

## 克隆并构建底盘

```sh
git clone --branch chassis --single-branch https://github.com/XCiscoding/Transport-Car.git
```

已经普通克隆过仓库的队友可直接执行 `git switch chassis`。在 STM32CubeIDE 1.19.0 中选择 **File → Import → General → Existing Projects into Workspace**，选底盘检出的根目录。导入已有工程 `PBRoBot`，选择 `Debug` 配置并执行 **Build Project**。成功产物为 `Debug/PBRoBot.elf`。

工程文件、STM32 HAL/CMSIS、启动代码和链接脚本都在 `chassis`。构建只需要这个分支和 CubeIDE 工具链。离线回归另需 Python 和主机 GCC，测试命令见[底盘 README](https://github.com/XCiscoding/Transport-Car/blob/chassis/README.md#验证入口)。

## 从 `main.c` 调用底盘

- [固件入口 `Core/Src/main.c`](https://github.com/XCiscoding/Transport-Car/blob/chassis/Core/Src/main.c) 调用 `chassis_app.c` 完成初始化、等待启动和运行调度。
- [厘米移动接口 `Core/Inc/chassis_move.h`](https://github.com/XCiscoding/Transport-Car/blob/chassis/Core/Inc/chassis_move.h) 提供 `Chassis_MoveCm(x_rpm, y_rpm, distance_cm)` 和 `Chassis_Service()`。命令必须恰有一个轴的速度非零，距离用正整数厘米。返回 1 表示接受命令，完成或失败由服务函数返回。
- 自定义入口沿用现有电机与 IMU 初始化，按动作触发提交一次移动请求。主循环先执行 `ImuMs901m_Service()`，再推进 `Chassis_Service()`。现有 `Mission_Service()` 已负责推进底盘，直接接入时由一处主循环负责调用。
- [旧任务表 `Core/Src/mission.c`](https://github.com/XCiscoding/Transport-Car/blob/chassis/Core/Src/mission.c) 演示了如何提交动作和处理状态。旧车七段路线保存在任务档。默认固件使用单段调试档，上电待命，KEY0 释放后再次按下只运行一段，结束后停车。运行档和标定位置见[底盘使用说明](https://github.com/XCiscoding/Transport-Car/blob/chassis/README.md#调试入口与整车任务入口)。

## 当前验收范围

底盘起始提交为 [`1056527`](https://github.com/XCiscoding/Transport-Car/tree/105652712c3fa6cf648085afd292aeac009f8864)。软件验收覆盖独立构建和底盘调用链。目标车的硬件适配、烧录和实车运动待后续验证。
