# Transport-Car

工创赛搬运车项目。当前可获取的是 **STM32F407 底盘调试基线**，CubeIDE 工程名为 **Transfer Car**。

**[进入当前完整工程 → chassis](https://github.com/XCiscoding/Transport-Car/tree/chassis)** · **[详细构建、参数与测试说明](https://github.com/XCiscoding/Transport-Car/blob/chassis/README.md)**

`main` 当前只放这份导航首页，直接下载 main 不会得到固件。请按下方方式获取开发分支。

## 获取代码与编译

验证环境：**Windows + STM32CubeIDE 1.19.0**。工程目录与 CubeIDE 工作区使用纯英文路径，例如 `E:/STM32/Transport-Car`；中文目录本轮在链接阶段失败。不需要连接开发板即可编译。

1. 用自己的 GitHub 账号登录，按需接受协作者邀请。
2. 打开 [chassis 分支](https://github.com/XCiscoding/Transport-Car/tree/chassis)，点击 Code → Download ZIP，解压到英文路径；也可用下面的 Git 命令。
3. 在 CubeIDE 选择 File → Import → General → Existing Projects into Workspace，选代码根目录，导入 **Transfer Car**。
4. 选择 **Debug**，先执行 Project → Clean，再 Build Project。产物为 `Debug/Transfer Car.elf`。**Release** 配置可按同样步骤构建。

```sh
git clone --branch chassis --single-branch https://github.com/XCiscoding/Transport-Car.git
```

本工程保留手写外设初始化；不要直接按 `.ioc` Generate Code 覆盖现有源码。构建、测试的完整依赖与已知限制见[工程 README](https://github.com/XCiscoding/Transport-Car/blob/chassis/README.md)。

## 当前代码框架

```mermaid
flowchart TD
    A["main.c · 硬件初始化与主循环"] --> B["chassis_app.c · 初始化与单次运行调度"]
    B --> C["mission.c · 路线表与任务推进"]
    C --> D["chassis_move.c · 单轴厘米移动接口"]
    D --> E["chassis_route_runner.c · 加减速、进度、超时与停车"]
    E --> F["chassis.c · 四轮混控"]
    F --> G["motor.c · STEP / DIR / EN 输出"]
    H["IMU + chassis_heading.c · 航向纠偏"] --> E
    I["chassis_route.c + chassis_distance.c · 方向与脉冲里程换算"] --> E
```

实现位于 `Core/Src/`，接口与配置位于 `Core/Inc/`；`Drivers/` 是 HAL/CMSIS，`tests/` 是离线测试，`tools/` 是调试台工具。工程配置、启动文件、链接脚本、构建补充文件、测试和工具均已随基线提交。

| 要做什么 | 主要入口 |
| --- | --- |
| 修改路线方向、距离、速度 | `Core/Src/mission.c` 的 `route_test_plan[]` |
| 选择运行档 | `Core/Inc/main.h` 的 `APP_PROFILE_*` |
| 修改轮径、距离系数、加减速与时序 | `Core/Inc/chassis_config.h` |
| 航向控制 | `Core/Src/chassis_heading.c` / `Core/Inc/chassis_heading.h` |
| 查电机引脚与极性 | `Core/Inc/motor_board_config.h` |

## 分支与协作

| 分支 | 用途与当前状态 |
| --- | --- |
| [main](https://github.com/XCiscoding/Transport-Car/tree/main) | 导航首页；不作为固件导入目录 |
| [chassis](https://github.com/XCiscoding/Transport-Car/tree/chassis) | 已发布的完整底盘调试工程；当前基线为 [c17a10c](https://github.com/XCiscoding/Transport-Car/commit/c17a10c7da970c0608279628300a1d53a12e02fa) |
| [arm](https://github.com/XCiscoding/Transport-Car/tree/arm) | 机械臂开发分支，从 c17a10c 创建；保留完整工程，机械臂代码未在本次验收 |
| [vision](https://github.com/XCiscoding/Transport-Car/tree/vision) | 视觉开发分支，从 c17a10c 创建；保留完整工程，视觉尚未跑通 |

三个开发分支起步使用同一套完整工程，分支名表示主要分工，不表示只包含该模块。机械臂入口为 `arm_tune*`、`arm_grasp_*`，视觉入口为 `vision*`；当前默认运行档不启用它们。各模块独立提交和审核，改共享接口、引脚或默认运行档前先对齐；整车集成另行收敛，不直接把整个模块分支合并进只放首页的 main。

机械臂/视觉队友将上面的克隆命令分别改为 `--branch arm` 或 `--branch vision` 即可获取各自起始工程。

## 已验证与使用边界

发布基线 c17a10c 已通过 **45 项离线测试**，CubeIDE **Debug/Release 干净构建均 0 错误、0 警告**。这是软件验证，整车实物效果仍待现场验收。

**当前默认固件上电或每次复位后，会等待 IMU 稳定并自动执行一次 X+20 cm、25 RPM，随后停止，不循环。** 正常停车先减速，故障进入保护停止。距离来自输出 STEP 估计，实际轮向、走距、停稳和轮径系数仍需核实；不要按旧按键启动说明操作。

下载启动项已使用当前工程相对路径，但下载/回读脚本的 OpenOCD、探针序列号等仍属原调试台配置。换机器先核对，勿直接点击运行。视觉、机械臂联动和通用上位机运行时调控不作为本版已完成能力。
