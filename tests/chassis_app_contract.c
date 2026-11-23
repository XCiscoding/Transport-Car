#include "main.h"
#include "chassis_app.h"
#include "chassis_config.h"
#include "chassis_move.h"
#include "mission.h"
#include "motor_board_config.h"

#include <assert.h>

static uint32_t now;
static GPIO_PinState key = GPIO_PIN_RESET;
static uint8_t accept_start = 1U;
static uint8_t action_finished;
static uint32_t start_calls;
static uint32_t run_calls;
static uint32_t stop_calls;
static uint32_t imu_updates;

/** @brief Supply deterministic time and input samples in place of hardware. */
uint32_t HAL_GetTick(void) { return now; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    assert(port == CHASSIS_START_KEY_PORT && pin == CHASSIS_START_KEY_PIN);
    return key;
}
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *gpio)
{
    assert(port == CHASSIS_START_KEY_PORT && gpio->Pin == CHASSIS_START_KEY_PIN);
    assert(gpio->Mode == GPIO_MODE_INPUT && gpio->Pull == GPIO_PULLUP);
}

/** @brief Replace peripheral and underlying motion initialization with inert stubs. */
HAL_StatusTypeDef Motor_Init(void) { return HAL_OK; }
void Chassis_Init(void) {}
void ChassisHeading_Init(void) {}
void ImuMs901m_Init(void) {}
void ImuMs901m_Service(void) { imu_updates++; }
void Chassis_Stop(void) { stop_calls++; }

#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
/** @brief Check the single-segment entry passes its central configuration unchanged. */
uint8_t Chassis_MoveCm(int16_t x, int16_t y, uint16_t distance)
{
    assert(x == CHASSIS_SINGLE_SEGMENT_X_RPM);
    assert(y == CHASSIS_SINGLE_SEGMENT_Y_RPM);
    assert(distance == CHASSIS_SINGLE_SEGMENT_DISTANCE_CM);
    start_calls++;
    return accept_start;
}
ChassisMoveStatus Chassis_Service(void)
{
    assert(imu_updates != 0U);
    run_calls++;
    return action_finished ? CHASSIS_MOVE_COMPLETE : CHASSIS_MOVE_IN_PROGRESS;
}
#else
/** @brief Verify the mission entry owns the execution calls, with no acceptance gate from vision. */
void Mission_Init(void) {}
uint8_t Mission_Start(void)
{
    start_calls++;
    return accept_start;
}
MissionStatus Mission_Service(void)
{
    assert(imu_updates != 0U);
    run_calls++;
    return action_finished ? MISSION_FAILED : MISSION_IN_PROGRESS;
}
void Vision_Init(void) {}
void Vision_EnableReceiveOnly(void) {}
void Vision_Service(void) {}
#endif

/** @brief Advance simulated time, set the key level, and service one application tick. */
static void tick(uint32_t elapsed, GPIO_PinState level)
{
    now += elapsed;
    key = level;
    imu_updates = 0U;
    ChassisApp_Service();
}

/** @brief Check both profiles reject boot-held keys and lock out repeated requests. */
int main(void)
{
    assert(ChassisApp_Init() == 1U);
    tick(100U, GPIO_PIN_RESET);
    tick(100U, GPIO_PIN_SET);
    tick(5U, GPIO_PIN_RESET);
    tick(100U, GPIO_PIN_RESET);
    assert(start_calls == 0U && run_calls == 0U);

    tick(5U, GPIO_PIN_SET);
    tick(40U, GPIO_PIN_SET);
    tick(2U, GPIO_PIN_RESET);
    tick(10U, GPIO_PIN_SET);
    assert(start_calls == 0U && run_calls == 0U);
    tick(2U, GPIO_PIN_RESET);
    tick(40U, GPIO_PIN_RESET);
    assert(start_calls == 1U && run_calls == 0U);

    tick(1U, GPIO_PIN_RESET);
    assert(run_calls == 1U && stop_calls == 0U);
    action_finished = 1U;
    tick(1U, GPIO_PIN_RESET);
    assert(run_calls == 2U && stop_calls == 1U);
    tick(50U, GPIO_PIN_SET);
    tick(50U, GPIO_PIN_RESET);
    tick(50U, GPIO_PIN_RESET);
    assert(start_calls == 1U && run_calls == 2U && stop_calls == 1U);

    key = GPIO_PIN_SET;
    assert(ChassisApp_Init() == 1U);
    accept_start = 0U;
    tick(40U, GPIO_PIN_SET);
    tick(1U, GPIO_PIN_RESET);
    tick(40U, GPIO_PIN_RESET);
    tick(40U, GPIO_PIN_RESET);
    assert(start_calls == 2U && run_calls == 2U && stop_calls == 2U);

    return 0;
}
