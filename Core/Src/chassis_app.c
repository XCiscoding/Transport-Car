#include "main.h"

#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT || APP_PROFILE_CM_ROUTE_TEST

#include "chassis_app.h"
#include "chassis.h"
#include "chassis_heading.h"
#include "imu_ms901m.h"
#include "motor.h"

#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
#include "chassis_config.h"
#include "chassis_move.h"
#else
#include "mission.h"
#endif

typedef enum {
    WAIT_FOR_START,
    RUNNING,
    STOPPED
} ChassisAppState;

static ChassisAppState app_state = STOPPED;
volatile uint8_t chassis_app_start_request;
volatile uint32_t chassis_app_start_accepted_count;
volatile uint32_t chassis_app_start_rejected_count;

/** @brief 初始化成功后挂起一次测试路线；上电和复位无需电脑发令。 */
uint8_t ChassisApp_Init(void)
{
    app_state = STOPPED;
    chassis_app_start_request = 0U;
    chassis_app_start_accepted_count = 0U;
    chassis_app_start_rejected_count = 0U;
    if (Motor_Init() != HAL_OK) {
        return 0U;
    }
    Chassis_Init();
    ImuMs901m_Init();
    ChassisHeading_Init();

#if APP_PROFILE_CM_ROUTE_TEST
    Mission_InitBenchRoute();
#endif
    app_state = WAIT_FOR_START;
    /* Only a successful initialization arms one run; final/fault states stay latched. */
    chassis_app_start_request = 1U;
    return 1U;
}

/** @brief 同一轮先更新 IMU，再由选中的入口独占底盘推进。 */
void ChassisApp_Service(void)
{
    uint8_t active;

    ImuMs901m_Service();
    Motor_ServiceDiagnostics();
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
        if (chassis_app_start_request != 1U) {
            return;
        }
        chassis_app_start_request = 0U;
#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
        active = Chassis_MoveCm(CHASSIS_SINGLE_SEGMENT_X_RPM,
                                CHASSIS_SINGLE_SEGMENT_Y_RPM,
                                CHASSIS_SINGLE_SEGMENT_DISTANCE_CM);
#else
        active = Mission_Start();
#endif
        /* Record firmware acceptance, independent of target motion or later stop. */
        if (active) chassis_app_start_accepted_count++;
        else chassis_app_start_rejected_count++;
    }

    app_state = active ? RUNNING : STOPPED;
    if (app_state == STOPPED) {
        Chassis_Stop();
    }
}

#endif
