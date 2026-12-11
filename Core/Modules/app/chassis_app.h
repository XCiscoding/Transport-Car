#ifndef CHASSIS_APP_H
#define CHASSIS_APP_H

#include <stdint.h>

/** @brief 测试档初始化成功时自动挂起一次请求；正常启动不由电脑写入。 */
extern volatile uint8_t chassis_app_start_request;
/** @brief Count accepted/rejected requests since initialization; observation only. */
extern volatile uint32_t chassis_app_start_accepted_count;
extern volatile uint32_t chassis_app_start_rejected_count;

/** @brief 先清旧状态；初始化成功后自动请求一次，失败不启动。 */
uint8_t ChassisApp_Init(void);

/** @brief 消费本次复位自动挂起的请求，推进运行档并锁存停车终态。 */
void ChassisApp_Service(void);

#endif /* CHASSIS_APP_H */
