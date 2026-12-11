# Transport-Car｜搬运车集成工程

STM32F407VETx / STM32CubeIDE 1.19.0，工程名Transfer Car。
main保存当前可构建的集成固件；chassis、arm、vision供对应负责人开发，经过PR再合入main。
先看[核心代码地图](Core/README.md)，协作流程见[开发与PR指南](CONTRIBUTING.md)，群内实操说明见[队伍指引](docs/TEAM_GUIDE.md)。

## 当前包含什么

底盘单轴厘米路线、四轮STEP/DIR/EN、MS901M航向、加减速与停止保护、独立脉冲/IMU/HOLD诊断。
已加入UART4/PC10、115200 TX-only的低频GCS1结果输出，协议说明见[回传说明](docs/TELEMETRY.md)。
软件验证不等于接线、板上映像、距离、载荷或实车停车通过；扫码、屏幕、K230识别和本队机构尚未实现。
默认源码：上电或每次复位后等待IMU稳定，执行X+20cm、25RPM一次，完成或失败锁停；不是等待电脑发启动。
当前X_CAL=0.85、Y_CAL=0.9、航向P=1.2只是源码值，距离校准仍待实测。

## 获取与构建

使用自己的GitHub账号加入协作，收到新版可用通知后克隆；工程及CubeIDE工作区使用纯英文路径。

~~~sh
git clone https://github.com/XCiscoding/Transport-Car.git
cd Transport-Car
~~~

CubeIDE：File → Import → General → Existing Projects into Workspace，导入仓库根目录Transfer Car。
Clean后分别构建Debug/Release，输出Debug/Transfer Car.elf、Release/Transfer Car.elf。
已验证环境Windows + CubeIDE 1.19.0；中文链接路径、Linux/macOS构建不作为已验证能力。
不要直接Generate Code：当前.ioc未完整描述手写TIM/UART等初始化。
必要.project/.cproject/.settings、makefile.init/targets、启动/链接文件及HAL/CMSIS必须一起保留。

## 目录与调参入口

| 位置 | 职责 |
| --- | --- |
| Core/Src、Inc、Startup | 平台入口、系统/中断、启动 |
| Core/Modules/app | 一次启动门、路线表、任务推进和结果回传 |
| Core/Modules/chassis | 厘米移动、距离、航向、路线运行器 |
| Core/Modules/motor、imu、control | 电机执行、IMU、PID |
| Core/Modules/bench | 独立诊断应用 |
| Drivers | 厂商HAL/CMSIS及许可证 |
| tests | 真实模块及跨模块离线合同，不纳入STM32源码收集 |
| tools | 电脑侧下载/回读工具及本机配置示例 |

路线方向/距离/速度只改Core/Modules/app/mission.c的route_test_plan[]。
轮径、XY系数、时序在chassis/chassis_config.h；航向参数在chassis/chassis_heading.h；
引脚/极性在motor/motor_board_config.h。Inc/main.h编译前恰选一个运行档，默认CM_ROUTE_TEST。
后续机构代码放Core/Modules/arm；STM32视觉通信/扫码/显示放Core/Modules/vision的camera/scan/screen；
K230程序独立放根目录camera。上述待接入目录不代表已有实现，新增时附模块README和验证。

## 离线测试与本机工具

先复制tools/local_config.example.json为tools/local_config.json，填写实际IDE工具链位置与自己的探针设置。
本机配置和编译器扫描缓存不提交；不要删除保留构建环境修复的org.eclipse.cdt.core.prefs。
完整测试中的构建/工具合同需要该IDE工具链配置，但不会打开探针或串口。先构建Debug，再运行：

~~~sh
python -B -X utf8 -m unittest discover -s tests -p "test_*.py" -v
~~~

本版有36项默认合同，覆盖真实app+mission冷启动、复位、完成不循环、失败锁停及电机/航向/回传/下载入口。
两工具--dry-run不打开设备。实际下载/复位会涉及默认自动运行，需按现场测试卡另行确认。
原地图上位机目前在独立项目工作区，本次未把页面/后台/真实数据混入固件仓库；构建不依赖该上位机。

## 代码来源与使用边界

保留main/chassis历史，在当前树清除旧PCA9685五关节抓球与旧视觉实验。纯参考留历史，不作为本队已接入模块。
移植、克隆或交接先核硬件、业务、依赖及验证入口，同时清理文件、内部代码、运行档、配置、测试和说明。
必要依赖、诊断和保护不按未启用直接删除。源码、构建、烧录、物理效果分别记录。
