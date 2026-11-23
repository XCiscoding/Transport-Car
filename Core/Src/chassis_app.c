#include "main.h"

#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT || APP_PROFILE_CM_ROUTE_TEST

#include "chassis_app.h"
#include "chassis.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"
#include "motor_board_config.h"

#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
#include "chassis_config.h"
#include "chassis_move.h"
#else
#include "mission.h"
#include "vision.h"
#endif

#define START_KEY_DEBOUNCE_MS 30U

typedef enum {
    WAIT_FOR_RELEASE,
    WAIT_FOR_PRESS,
    RUNNING,
    STOPPED
} ChassisAppState;

static ChassisAppState app_state = STOPPED;
static GPIO_PinState last_key_sample;
static uint32_t key_changed_ms;

/** @brief 复用底盘、航向和 IMU 初始化，建立按键的上电采样基线。 */
uint8_t ChassisApp_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    if (Motor_Init() != HAL_OK) {
        return 0U;
    }
    Chassis_Init();
    ImuMs901m_Init();
    ChassisHeading_Init();

    /* Motor_Init 已为板级 KEY0 所在的 GPIOB 开时钟。 */
    gpio.Pin = CHASSIS_START_KEY_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(CHASSIS_START_KEY_PORT, &gpio);
    last_key_sample = HAL_GPIO_ReadPin(CHASSIS_START_KEY_PORT, CHASSIS_START_KEY_PIN);
    key_changed_ms = HAL_GetTick();
    app_state = WAIT_FOR_RELEASE;

#if APP_PROFILE_CM_ROUTE_TEST
    Mission_Init();
    Vision_Init();
    Vision_EnableReceiveOnly();
#endif
    return 1U;
}

/** @brief 稳定释放后接受一次新的稳定按下，滤掉上电长按和按键抖动。 */
static uint8_t ChassisApp_StartRequested(void)
{
    GPIO_PinState key = HAL_GPIO_ReadPin(CHASSIS_START_KEY_PORT, CHASSIS_START_KEY_PIN);
    uint32_t now = HAL_GetTick();

    if (key != last_key_sample) {
        last_key_sample = key;
        key_changed_ms = now;
    }
    if ((uint32_t)(now - key_changed_ms) < START_KEY_DEBOUNCE_MS) {
        return 0U;
    }
    if (app_state == WAIT_FOR_RELEASE) {
        if (key == GPIO_PIN_SET) {
            app_state = WAIT_FOR_PRESS;
        }
        return 0U;
    }
    return key == GPIO_PIN_RESET;
}

/** @brief 同一轮先更新 IMU，再由选中的入口独占底盘推进。 */
void ChassisApp_Service(void)
{
    uint8_t active;

    ImuMs901m_Service();
#if APP_PROFILE_CM_ROUTE_TEST
    Vision_Service();
#endif
    if (app_state == STOPPED) {
        return;
    }

    if (app_state == RUNNING) {
#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
        active = Chassis_Service() == CHASSIS_MOVE_IN_PROGRESS;
#else
        active = Mission_Service() == MISSION_IN_PROGRESS;
#endif
    } else {
        if (ChassisApp_StartRequested() == 0U) {
            return;
        }
#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
        active = Chassis_MoveCm(CHASSIS_SINGLE_SEGMENT_X_RPM,
                                CHASSIS_SINGLE_SEGMENT_Y_RPM,
                                CHASSIS_SINGLE_SEGMENT_DISTANCE_CM);
#else
        active = Mission_Start();
#endif
    }

    app_state = active ? RUNNING : STOPPED;
    if (app_state == STOPPED) {
        Chassis_Stop();
    }
}

#endif
