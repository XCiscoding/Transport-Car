#include "mission.h"

#include "chassis.h"
#include "chassis_move.h"

typedef enum {
    MISSION_ACTION_MOVE = 0U,
    MISSION_ACTION_TASK_STOP
} MissionAction;

typedef struct {
    uint8_t action;
    int16_t x_rpm;
    int16_t y_rpm;
    uint16_t distance_cm;
} MissionStep;

/* 横移偏差复测：复位后仅以25RPM执行X+20cm，沿用首次Yaw和原停车逻辑。 */
static const MissionStep route_test_plan[] = {
    { .action = MISSION_ACTION_MOVE, .x_rpm = 25, .y_rpm = 0,  .distance_cm = 20 },
    { .action = MISSION_ACTION_TASK_STOP }
};

#define MISSION_STEP_COUNT(plan) ((uint32_t)(sizeof(plan) / sizeof((plan)[0])))

static uint32_t mission_index;
static MissionStatus mission_status = MISSION_IDLE;

/**
 * @brief 启动当前试跑表中的MOVE，或执行表末的停车动作。
 * @return 1表示当前步骤被接受；0表示数据无效或厘米运动入口拒绝。
 */
static uint8_t Mission_StartCurrent(void)
{
    const MissionStep *step;

    while (mission_index < MISSION_STEP_COUNT(route_test_plan)) {
        step = &route_test_plan[mission_index];
        if (step->action == MISSION_ACTION_MOVE) {
            return Chassis_MoveCm(step->x_rpm, step->y_rpm, step->distance_cm);
        }
        if (step->action == MISSION_ACTION_TASK_STOP) {
            Chassis_Stop();
            mission_status = MISSION_COMPLETE;
            return 1U;
        }
        return 0U;
    }

    return 0U;
}

/** @brief 清空当前试跑表进度并进入待命，不提交任何运动。 */
void Mission_InitBenchRoute(void)
{
    mission_index = 0U;
    mission_status = MISSION_IDLE;
}

/** @brief 只有待命任务可以接受一次启动请求。 */
uint8_t Mission_Start(void)
{
    if (mission_status != MISSION_IDLE) {
        return 0U;
    }
    mission_status = MISSION_IN_PROGRESS;
    if (Mission_StartCurrent() == 0U) {
        mission_status = MISSION_FAILED;
        Chassis_Stop();
        return 0U;
    }
    return 1U;
}

/**
 * @brief 只在当前厘米段正常完成后推进路线；任何失败都统一停车并锁存。
 * @return 任务运行状态；终态不会自动回到首段。
 */
MissionStatus Mission_Service(void)
{
    ChassisMoveStatus status;

    if (mission_status != MISSION_IN_PROGRESS) {
        return mission_status;
    }

    status = Chassis_Service();
    if (status == CHASSIS_MOVE_FAILED) {
        mission_status = MISSION_FAILED;
        Chassis_Stop();
        return mission_status;
    }
    if (status != CHASSIS_MOVE_COMPLETE) {
        return MISSION_IN_PROGRESS;
    }

    mission_index++;
    if (Mission_StartCurrent() == 0U) {
        mission_status = MISSION_FAILED;
        Chassis_Stop();
    }
    return mission_status;
}
