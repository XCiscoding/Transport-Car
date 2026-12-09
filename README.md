# Transport-Car｜底盘调试基线

STM32F407VETx 固件工程，CubeIDE 工程名为 **Transfer Car**。当前版本用于底盘单段调试；整车任务、视觉和机械臂联动尚未验收。

**默认行为：上电或每次复位后，等待 IMU 稳定，再自动执行一次 X+20 cm、25 RPM。完成或失败后保持停止，不循环。** 初次接实物前必须确认轮向、供电、接线和试跑空间。构建成功不代表距离、方向或物理停稳通过。

## 1. 获取与构建

团队当前底盘分支为 `chassis`；`main` 暂为导航首页。发布审核通过后，以下命令获取底盘基线：

```sh
git clone --branch chassis --single-branch https://github.com/XCiscoding/Transport-Car.git
```

本版验证环境为 **Windows + STM32CubeIDE 1.19.0**。构建依赖 IDE 自带 ARM GCC、Make 和 BusyBox；工程使用 Windows cmd 规则，尚未验证 Linux/macOS。构建不需要连接开发板。

工程目录与 CubeIDE 工作区请使用纯英文路径，例如 `E:/STM32/Transport-Car`。本轮中文路径下实际编译后在链接阶段失败，ARM 链接器未正确识别中文链接脚本路径；不能把中文路径支持当作已验证能力。

1. 打开 CubeIDE，选择 File → Import → General → Existing Projects into Workspace。
2. 选择克隆目录，导入 `Transfer Car`。不要导入历史名称 `PBRoBot`。
3. 选择 Debug，执行 Project → Clean，再 Build Project。Release 配置可按同样方式构建。
4. 产物为 `Debug/Transfer Car.elf` 或 `Release/Transfer Car.elf`，同目录有 MAP。构建产物不提交到 Git。

`.settings/org.eclipse.cdt.core.prefs` 保留两配置移除继承 SHELL 的构建设置；`makefile.init`、`makefile.targets` 和 `makefile.defs` 均为构建输入，不要遗漏。使用独立 CubeIDE 工作区，避免重复导入同名工程。

当前 `.ioc` 不完整描述代码中的手写外设初始化，请勿直接点击 Generate Code 覆盖本工程；本基线按现有 C/H 与工程配置构建。

## 2. 代码结构与运行

```text
main.c                    硬件初始化、运行档选择、主循环
  → chassis_app.c         初始化底盘/IMU、申请一次运行、终态锁停
  → mission.c             路线表、步骤推进、任务完成与失败
  → chassis_move.c        校验单轴厘米指令，创建路线段
  → chassis_route_runner.c 等待稳定、加减速、进度、超时与停车
  → chassis.c             车体运动及航向修正 → 四轮 RPM
  → motor.c               四路 STEP/DIR/EN 输出与安全停止

chassis_route.c           方向与路线参数解析
chassis_distance.c        厘米/STEP 换算、四轮脉冲里程投影
chassis_heading.c         航向保持、纠偏与健康检查
imu_ms901m.c / parser     IMU 接收与解析
pid_position.c            PID 计算
```

以上实现位于 `Core/Src/`，接口与配置位于 `Core/Inc/`。`Drivers/` 为 HAL/CMSIS，`Core/Startup/` 为芯片启动代码。视觉 `vision*` 和机械臂 `arm*` 作为独立运行档保留，当前默认路线不启用；视觉未跑通，不能当作已验证能力。

初始化成功后由固件自动申请一次任务。路线运行器等待至少 3 秒并确认 IMU 就绪；5 秒仍未就绪则失败锁停。正常行进按剩余脉冲提前减速，收至零速并软件静置 200 ms 后完成；超时、航向异常或输出失败进入保护停止。软件静置不证明实车停稳。距离来自输出 STEP 估计，尚非编码器/地面位置反馈。

## 3. 修改与分工入口

| 目的 | 入口 |
| --- | --- |
| 默认路线方向、距离、速度 | `Core/Src/mission.c` 的 `route_test_plan[]` |
| 运行档选择 | `Core/Inc/main.h` 的 `APP_PROFILE_*`，必须只有一个为 1 |
| 轮径、X/Y 距离系数、加减速与时序 | `Core/Inc/chassis_config.h` |
| 航向控制参数 | `Core/Inc/chassis_heading.h` |
| 电机引脚、极性与定时器 | `Core/Inc/motor_board_config.h` |
| 电机细分单位 | `Core/Inc/motor_units.h` |

当前轮径为 100 mm；X_CAL=0.922、Y_CAL=0.90 为旧车候选，需本车分别复测。独立单段档的 Y+10 cm 参数不控制当前默认路线；默认路线以 mission.c 为准。路线末条保留 TASK_STOP。

队友从 `chassis` 基线建立自己的模块分支，提交时说明输入/输出、改动文件及验证结果；修改共享接口、引脚或运行档时先对齐。模块通过与整车联调通过分别记录。

## 4. 离线测试

测试不会打开串口、连接调试器或驱动电机。需要 Python 3（本次验证 3.10）、可在 PATH 执行的主机 GCC，以及带 Tcl 的 tkinter。主机 GCC 与 IDE 的 ARM GCC 是两套编译器。

完整测试还使用本机 CubeIDE 的 Make/ARM 工具，以及本轮生成的 Debug ELF，所以**先构建 Debug，再运行完整测试**：

```powershell
python -B -X utf8 -m unittest discover -s tests -p "test_*.py" -v
```

当前 `test_build_entry.py` 通过 `tools/program_wireless_dap_route.py` 的 PLUGINS 定位本机 CubeIDE，路径尚为本机专用。换机器可先运行不依赖该路径的主要行为合同：

```powershell
python -B -X utf8 -m unittest discover -s tests -p "test_chassis*.py" -v
python -B -X utf8 -m unittest discover -s tests -p "test_mission.py" -v
python -B -X utf8 -m unittest discover -s tests -p "test_motor*.py" -v
python -B -X utf8 -m unittest discover -s tests -p "test_reset_route.py" -v
```

测试覆盖真实 app+mission 的冷启动、完成不循环、再次初始化和失败锁停，以及运行器、电机组合、低速脉冲连续性和下载脚本不重复发启动。离线通过不代表其他运行档已逐档构建或实车验收。

## 5. 下载与诊断工具的边界

`Transfer Car F407 Wireless DAP - Program and Run.launch` 已使用项目相对路径和 PATH 中的 Python；它不再固定指向原作者的 D 盘工程。**它仍不是通用烧录入口**：两个 Python 工具中 OpenOCD 插件位置、适配器序列号及传输参数为原调试台配置，换机器必须先按自己的 IDE/探针核对，勿直接点击。

该启动项没有自动构建链；先手动构建 Debug。工具会拒绝比源码/构建输入旧的 ELF。下载工具正常运行会烧录、校验并让固件执行一次；`--program-only` 会下载并保持 CPU halt，后续复位或 resume 仍会自动执行路线。工具本轮仅作离线测试，未连接或操作设备。

`tools/read_chassis_outputs.py` 用于当前诊断固件的只读回查；硬件参数同样需核对。它不会主动复位或发起路线，但数字回读不能替代实际波形、接线和电机响应证据。

## 6. 本版范围

旧地图/检查点占位和旧 USART3 电机链已退役；当前保留 STEP/DIR 后端、航向控制和故障保护。App/Mission 整合、目录迁移及机械臂/视觉进一步删除不在本版范围。

本仓库当前没有通用运行时上位机调控接口，地图模拟不等于真实控制。现有协议格式与后续整车接口尚未冻结。第三方依赖保留其原许可证；本版不替项目新增开源许可。

源码、离线测试、构建、下载与实车效果分别验收。发布说明中的实测空缺继续保留，不能因本基线可构建就标整车完成。
