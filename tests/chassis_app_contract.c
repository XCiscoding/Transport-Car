#include "main.h"
#include "chassis_app.h"
#include "chassis_config.h"
#include "chassis_move.h"
#include "mission.h"
#include <assert.h>

static uint8_t accept_start=1U, action_finished, init_failed;
static uint32_t start_calls, run_calls, stop_calls, imu_updates;
/** @brief Simulate successful or failed motor initialization without hardware. */
HAL_StatusTypeDef Motor_Init(void) { return init_failed ? HAL_ERROR : HAL_OK; }
/** @brief Inert dependencies keep the real application state machine under test. */
void Motor_ServiceDiagnostics(void) {}
void Chassis_Init(void) {}
void ChassisHeading_Init(void) {}
void ImuMs901m_Init(void) {}
void ImuMs901m_Service(void) { imu_updates++; }
void Chassis_Stop(void) { stop_calls++; }
#if APP_PROFILE_CHASSIS_SINGLE_SEGMENT
/** @brief Preserve all existing single-segment command parameters. */
uint8_t Chassis_MoveCm(int16_t x,int16_t y,uint16_t distance) {
    assert(x==CHASSIS_SINGLE_SEGMENT_X_RPM && y==CHASSIS_SINGLE_SEGMENT_Y_RPM);
    assert(distance==CHASSIS_SINGLE_SEGMENT_DISTANCE_CM);start_calls++;return accept_start;
}
/** @brief Supply controlled completion or failure to the real app. */
ChassisMoveStatus Chassis_Service(void) {
    assert(imu_updates);run_calls++;
    return action_finished==2U ? CHASSIS_MOVE_FAILED : action_finished ? CHASSIS_MOVE_COMPLETE : CHASSIS_MOVE_IN_PROGRESS;
}
#else
/** @brief Stub mission dependencies; the separate reset route test links real mission.c. */
void Mission_InitBenchRoute(void) {}
uint8_t Mission_Start(void) {start_calls++;return accept_start;}
MissionStatus Mission_Service(void) {
    assert(imu_updates);run_calls++;
    return action_finished==2U ? MISSION_FAILED : action_finished ? MISSION_COMPLETE : MISSION_IN_PROGRESS;
}
#endif
/** @brief Boot and reset each authorize one run; completion, rejection and faults never loop. */
int main(void) {
    chassis_app_start_request=2U;
    assert(ChassisApp_Init()==1U);
    assert(chassis_app_start_request==1U && start_calls==0U);
    ChassisApp_Service(); /* No computer request is written. */
    assert(start_calls==1U && run_calls==0U && chassis_app_start_request==0U);
    assert(chassis_app_start_accepted_count==1U && chassis_app_start_rejected_count==0U);
    chassis_app_start_request=1U; /* A legacy host cannot cause a second route. */
    ChassisApp_Service();assert(start_calls==1U && run_calls==1U);
    action_finished=1U;ChassisApp_Service();
    for(unsigned i=0;i<100U;i++)ChassisApp_Service();
    assert(start_calls==1U && run_calls==2U && stop_calls==1U);
    action_finished=0U;
    assert(ChassisApp_Init()==1U && chassis_app_start_accepted_count==0U);
    ChassisApp_Service();assert(start_calls==2U && chassis_app_start_accepted_count==1U);
    action_finished=2U;ChassisApp_Service();ChassisApp_Service();
    assert(start_calls==2U && stop_calls==2U);
    accept_start=0U;assert(ChassisApp_Init()==1U);ChassisApp_Service();ChassisApp_Service();
    assert(start_calls==3U && stop_calls==3U);
    assert(chassis_app_start_accepted_count==0U && chassis_app_start_rejected_count==1U);
    init_failed=1U;assert(ChassisApp_Init()==0U && chassis_app_start_request==0U);
    ChassisApp_Service();assert(start_calls==3U);
    return 0;
}
