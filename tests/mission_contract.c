#include "mission.h"
#include "chassis_move.h"
#include <assert.h>

typedef struct {
    int16_t x_rpm;
    int16_t y_rpm;
    uint16_t distance_cm;
} CapturedMove;

static CapturedMove captured_moves[8];
static uint32_t move_calls, stop_calls, service_calls;
static uint8_t accept_move = 1U;
static ChassisMoveStatus service_status = CHASSIS_MOVE_IN_PROGRESS;

/** @brief 记录当前任务实际提交的厘米命令，拒绝时不产生移动。 */
uint8_t Chassis_MoveCm(int16_t x_rpm, int16_t y_rpm, uint16_t distance_cm)
{
    if (accept_move == 0U || move_calls >= 8U) return 0U;
    captured_moves[move_calls++] = (CapturedMove){x_rpm, y_rpm, distance_cm};
    return 1U;
}

/** @brief 返回可控段状态，检查任务不会在运动未完成时重复提交。 */
ChassisMoveStatus Chassis_Service(void)
{
    service_calls++;
    return service_status;
}

/** @brief 记录统一停车出口，验证正常与故障路径的锁存。 */
void Chassis_Stop(void)
{
    stop_calls++;
}

/** @brief 验证当前X+20cm路线、完成不循环、再次初始化及失败锁停。 */
int main(void)
{
    Mission_InitBenchRoute();
    assert(Mission_Service() == MISSION_IDLE);
    assert(move_calls == 0U && service_calls == 0U && stop_calls == 0U);
    assert(Mission_Start() == 1U);
    assert(Mission_Start() == 0U);
    assert(move_calls == 1U);
    assert(captured_moves[0].x_rpm == 25 && captured_moves[0].y_rpm == 0);
    assert(captured_moves[0].distance_cm == 20U);
    assert(Mission_Service() == MISSION_IN_PROGRESS);
    assert(move_calls == 1U);

    service_status = CHASSIS_MOVE_COMPLETE;
    assert(Mission_Service() == MISSION_COMPLETE);
    assert(stop_calls == 1U);
    assert(Mission_Service() == MISSION_COMPLETE);
    assert(Mission_Start() == 0U);
    assert(move_calls == 1U && stop_calls == 1U);

    service_status = CHASSIS_MOVE_IN_PROGRESS;
    Mission_InitBenchRoute();
    assert(Mission_Start() == 1U && move_calls == 2U);
    assert(captured_moves[1].x_rpm == 25 && captured_moves[1].y_rpm == 0);
    assert(captured_moves[1].distance_cm == 20U);
    service_status = CHASSIS_MOVE_FAILED;
    const uint32_t stops_before_failure = stop_calls;
    assert(Mission_Service() == MISSION_FAILED);
    assert(stop_calls == stops_before_failure + 1U);
    const uint32_t stops_after_failure = stop_calls;
    assert(Mission_Service() == MISSION_FAILED && Mission_Start() == 0U);
    assert(move_calls == 2U && stop_calls == stops_after_failure);

    Mission_InitBenchRoute();
    accept_move = 0U;
    assert(Mission_Start() == 0U);
    assert(Mission_Service() == MISSION_FAILED);
    assert(stop_calls == stops_after_failure + 1U);
    assert(move_calls == 2U);
    assert(Mission_Service() == MISSION_FAILED && Mission_Start() == 0U);
    assert(stop_calls == stops_after_failure + 1U);
    return 0;
}
