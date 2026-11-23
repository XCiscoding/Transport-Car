#ifndef CHASSIS_APP_H
#define CHASSIS_APP_H

#include <stdint.h>

/** @brief 初始化底盘和启动按键，四轮保持停止。返回 1 表示初始化成功。 */
uint8_t ChassisApp_Init(void);

/** @brief 更新传感器，等待启动按键，推进当前运行档并锁存停车终态。 */
void ChassisApp_Service(void);

#endif /* CHASSIS_APP_H */
