#include "main.h"
#include "chassis_app.h"
#include "chassis_move.h"
#include <assert.h>
#include <string.h>

static unsigned moves, stops;
static uint8_t init_error, reject_move;
static ChassisMoveStatus status=CHASSIS_MOVE_IN_PROGRESS;
static int16_t captured_x[8],captured_y[8];
/** @brief Use inert board stubs; link the real app and mission layers together. */
HAL_StatusTypeDef Motor_Init(void){return init_error ? HAL_ERROR : HAL_OK;}
void Motor_ServiceDiagnostics(void){}
void Chassis_Init(void){status=CHASSIS_MOVE_IN_PROGRESS;}
void ChassisHeading_Init(void){}
void ImuMs901m_Init(void){}
void ImuMs901m_Service(void){}
void Chassis_Stop(void){stops++;}
/** @brief Capture actual mission commands while leaving motor timing to its existing tests. */
uint8_t Chassis_MoveCm(int16_t x,int16_t y,uint16_t cm){
    if(reject_move)return 0U;
    assert(moves<8U && cm==20U);captured_x[moves]=x;captured_y[moves]=y;moves++;
    status=CHASSIS_MOVE_IN_PROGRESS;return 1U;
}
/** @brief Make each downstream segment complete or fail on demand. */
ChassisMoveStatus Chassis_Service(void){return status;}
/** @brief Prove cold boot, completion, reset and failure semantics without a host request. */
int main(int argc,char **argv){
    assert(argc==2);
    if(!strcmp(argv[1],"init-fail")){
        init_error=1U;assert(!ChassisApp_Init());ChassisApp_Service();assert(!moves);return 0;
    }
    if(!strcmp(argv[1],"reject")){
        reject_move=1U;assert(ChassisApp_Init());ChassisApp_Service();
        for(unsigned i=0;i<50U;i++)ChassisApp_Service();
        assert(!moves && stops && chassis_app_start_rejected_count==1U);return 0;
    }
    if(!strcmp(argv[1],"motion-fail")){
        assert(ChassisApp_Init());ChassisApp_Service();assert(moves==1U);
        status=CHASSIS_MOVE_FAILED;ChassisApp_Service();
        for(unsigned i=0;i<50U;i++)ChassisApp_Service();
        assert(moves==1U && stops);return 0;
    }
    assert(!strcmp(argv[1],"reset-twice"));
    for(unsigned cycle=0;cycle<2U;cycle++){
        unsigned base=moves;
        assert(ChassisApp_Init());assert(moves==base && chassis_app_start_accepted_count==0U);
        ChassisApp_Service();assert(moves==base+1U && chassis_app_start_accepted_count==1U);
        assert(captured_x[base]==25 && captured_y[base]==0);
        ChassisApp_Service();assert(moves==base+1U);
        unsigned stops_before_completion=stops;
        status=CHASSIS_MOVE_COMPLETE;ChassisApp_Service();
        assert(moves==base+1U && stops>stops_before_completion);
        chassis_app_start_request=1U;
        for(unsigned i=0;i<100U;i++)ChassisApp_Service();
        assert(moves==base+1U && chassis_app_start_accepted_count==1U);
    }
    assert(moves==2U);return 0;
}

void ChassisTelemetry_Init(void) {}
void ChassisTelemetry_Service(void) {}
