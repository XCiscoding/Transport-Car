#ifndef MISSION_H
#define MISSION_H

#include <stdint.h>

/** 当前任务路线的可观测终态；实体结果必须另行记录。 */
typedef enum {
    MISSION_IN_PROGRESS = 0U,
    MISSION_COMPLETE,
    MISSION_FAILED,
    MISSION_IDLE
} MissionStatus;

/**
 * @brief 在底盘已停车的启动阶段初始化任务状态，不提交任何动作。
 */
void Mission_Init(void);

/**
 * @brief 在收到明确启动请求后提交任务的第一步。
 * @return 1表示接受，0表示当前任务不在待命状态或首步被拒绝。
 */
uint8_t Mission_Start(void);

/**
 * @brief 推进当前任务路线一次；每个MOVE完成后才允许启动下一步。
 * @return 待命、运行中、完成或失败；终态不会自动重新启动。
 */
MissionStatus Mission_Service(void);

#endif /* MISSION_H */
