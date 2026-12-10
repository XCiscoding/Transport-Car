/** @file bench.c Bounded diagnostics extracted from the existing main. */
#include "main.h"
#include "bench.h"
#include "motor.h"
#include "imu_ms901m.h"
#include "chassis.h"
#include "chassis_heading.h"
extern volatile uint32_t app_runtime_profile_marker;
#if APP_PROFILE_STEP_TEST
/* 四路一次性证明保持可配置，但可见运行时长和总超时必须始终有界。 */
#define MOTOR_TEST_RPM                     30.0f
#define MOTOR_TEST_STEPS                  9600U
#define MOTOR_TEST_STABILIZE_MS             500U
#define MOTOR_TEST_TIMEOUT_MARGIN_MS      1000U
#endif
#if APP_PROFILE_STEP_TEST
typedef enum
{
  STEP_TEST_BOOT_SAFE = 0,
  STEP_TEST_STABILIZE,
  STEP_TEST_RUN_ONCE,
  STEP_TEST_STOP_LATCHED
} StepTestState;

static StepTestState motor_test_state = STEP_TEST_BOOT_SAFE;
static uint32_t motor_test_state_started_at = 0U;
#endif
#if APP_PROFILE_STEP_TEST
/**
 * @brief 停止全部电机并清除有限脉冲上限。
 *
 * 本测试不拥有路线或底盘状态；正常完成、启动失败和超时都复用同一全停出口。
 */
static void StepTest_Stop(void)
{
  uint32_t index;

  Motor_StopAll();
  for (index = 0U; index < (uint32_t)MOTOR_ID_COUNT; ++index)
  {
    Motor_SetStepLimit((MotorId)index, 0U);
  }
}

/**
 * @brief 从统一脉冲数和RPM计算四路测试的理论时长。
 * @return 理论时长，单位毫秒。
 */
static uint32_t StepTest_ExpectedTimeMs(void)
{
  return (uint32_t)(((float)MOTOR_TEST_STEPS * 60000.0f) /
                    ((float)MOTOR_STEPS_PER_REV * MOTOR_TEST_RPM) + 0.5f);
}

/**
 * @brief 稳定窗口结束后只提交一次四路有限脉冲动作。
 *
 * 该画像不等待板载按键；进入终态锁存后不能再次提交动作。
 */
static void StepTest_StartRun(void)
{
  uint32_t index;

  StepTest_Stop();
  for (index = 0U; index < (uint32_t)MOTOR_ID_COUNT; ++index)
  {
    Motor_ResetStepCount((MotorId)index);
    Motor_SetStepLimit((MotorId)index, MOTOR_TEST_STEPS);
  }
  if (Motor_SetFourRpm(MOTOR_TEST_RPM,
                       MOTOR_TEST_RPM,
                       MOTOR_TEST_RPM,
                       MOTOR_TEST_RPM) != HAL_OK)
  {
    StepTest_Stop();
    motor_test_state = STEP_TEST_STOP_LATCHED;
    return;
  }

  motor_test_state_started_at = HAL_GetTick();
  motor_test_state = STEP_TEST_RUN_ONCE;
}

/**
 * @brief 在四路驱动器全部失能时进入安全启动状态。
 */
static void StepTest_Init(void)
{
  StepTest_Stop();
  motor_test_state_started_at = HAL_GetTick();
  motor_test_state = STEP_TEST_BOOT_SAFE;
}

/**
 * @brief 非阻塞推进一次性脉冲测试。
 *
 * 状态固定为BOOT_SAFE→STABILIZE→RUN_ONCE→STOP_LATCHED。正常完成、总超时
 * 或批量启动失败都会进入同一停车终态；只有硬件复位才允许重新运行。
 */
static void StepTest_Service(void)
{
  uint32_t index;
  uint8_t complete;

  switch (motor_test_state)
  {
    case STEP_TEST_BOOT_SAFE:
      StepTest_Stop();
      motor_test_state_started_at = HAL_GetTick();
      motor_test_state = STEP_TEST_STABILIZE;
      break;

    case STEP_TEST_STABILIZE:
      if ((HAL_GetTick() - motor_test_state_started_at) >= MOTOR_TEST_STABILIZE_MS)
      {
        StepTest_StartRun();
      }
      break;

    case STEP_TEST_RUN_ONCE:
      complete = 1U;
      for (index = 0U; index < (uint32_t)MOTOR_ID_COUNT; ++index)
      {
        if (Motor_GetStepCount((MotorId)index) < MOTOR_TEST_STEPS)
        {
          complete = 0U;
        }
      }
      if ((complete != 0U) ||
          ((HAL_GetTick() - motor_test_state_started_at) >=
           (StepTest_ExpectedTimeMs() + MOTOR_TEST_TIMEOUT_MARGIN_MS)))
      {
        StepTest_Stop();
        motor_test_state = STEP_TEST_STOP_LATCHED;
      }
      break;

    case STEP_TEST_STOP_LATCHED:
    default:
      break;
  }
}
#endif

#if APP_PROFILE_CONSTANT_HEADING_HOLD
/** 恒速复刻档的纵向基础速度；第一版不直接进入150 RPM目标档。 */
#define CONSTANT_HOLD_FORWARD_RPM             100.0f
/** 上电后保持全停并等待MS901M建零的最短时间。 */
#define CONSTANT_HOLD_STABILIZE_MS            3000U
/** IMU始终未就绪时的启动总超时；超时后全停锁存。 */
#define CONSTANT_HOLD_START_TIMEOUT_MS        5000U
/** 真正恒速、无正弦加减速的单次运行时长。 */
#define CONSTANT_HOLD_RUN_MS                  3000U
/** RAM中的活动画像标记：ASCII "HOLD"。 */
#define APP_CONSTANT_HEADING_HOLD_MARKER 0x484F4C44U
#endif
#if APP_PROFILE_CONSTANT_HEADING_HOLD
/** 恒速HOLD一次性测试的运行状态；到达STOP_LATCHED后只允许复位重启。 */
typedef enum
{
  CONSTANT_HOLD_BOOT_SAFE = 0U,
  CONSTANT_HOLD_STABILIZE,
  CONSTANT_HOLD_RUN_ONCE,
  CONSTANT_HOLD_STOP_LATCHED
} ConstantHoldState;

/** 恒速HOLD停止原因，供停机后通过RAM区分正常完成与首个失败层。 */
typedef enum
{
  CONSTANT_HOLD_STOP_NONE = 0U,
  CONSTANT_HOLD_STOP_COMPLETE,
  CONSTANT_HOLD_STOP_IMU_NOT_READY,
  CONSTANT_HOLD_STOP_HEADING_ARM,
  CONSTANT_HOLD_STOP_HEADING_FAULT,
  CONSTANT_HOLD_STOP_MOTOR_SUBMIT
} ConstantHoldStopReason;

/**
 * @brief 一次性恒速HOLD的只读运行诊断。
 *
 * 所有时间均为HAL毫秒计数；速度均为RPM。该结构只提供数字证据，不替代
 * 轮向、纠偏极性、30°恢复能力或地面轨迹的实物观察。
 */
typedef struct
{
  uint32_t state;
  uint32_t stop_reason;
  uint32_t state_started_ms;
  uint32_t run_started_ms;
  uint32_t last_applied_control_update;
  uint32_t command_submissions;
  uint32_t completed;
  float base_forward_rpm;
  float last_heading_w_rpm;
} ConstantHoldDiagnostics;

volatile ConstantHoldDiagnostics constant_hold_diag;
#endif
#if APP_PROFILE_CONSTANT_HEADING_HOLD
/**
 * @brief 停止恒速HOLD并进入不可自动恢复的终态。
 * @param reason 正常完成或首个失败原因。
 *
 * 本函数同时清零控制器历史和四轮输出。任何故障、运行超时或正常结束都走
 * 同一停车路径，避免某个失败分支遗漏失能。STOP_LATCHED不会自动重新启动。
 */
static void ConstantHold_Stop(ConstantHoldStopReason reason)
{
  Chassis_Stop();
  ChassisHeading_EndMotion();
  constant_hold_diag.last_heading_w_rpm = 0.0f;
  constant_hold_diag.stop_reason = (uint32_t)reason;
  constant_hold_diag.completed =
      (reason == CONSTANT_HOLD_STOP_COMPLETE) ? 1U : 0U;
  constant_hold_diag.state = CONSTANT_HOLD_STOP_LATCHED;
  constant_hold_diag.state_started_ms = HAL_GetTick();
}

/**
 * @brief 初始化恒速HOLD画像并保证四路电机保持失能。
 *
 * 初始化后先进入BOOT_SAFE；不会因本函数调用而启动电机。只有MS901M完成
 * 建零、航向目标锁定且最短稳定时间满足后，Service才允许进入RUN_ONCE。
 */
static void ConstantHold_Init(void)
{
  const ConstantHoldDiagnostics initial = {0};

  Chassis_Stop();
  ChassisHeading_EndMotion();
  constant_hold_diag = initial;
  constant_hold_diag.state = CONSTANT_HOLD_BOOT_SAFE;
  constant_hold_diag.state_started_ms = HAL_GetTick();
  constant_hold_diag.base_forward_rpm = CONSTANT_HOLD_FORWARD_RPM;
}

/**
 * @brief 按非阻塞状态机推进一次恒速、纯P航向保持测试。
 *
 * 状态顺序固定为BOOT_SAFE→STABILIZE→RUN_ONCE→STOP_LATCHED。RUN_ONCE
 * 期间基础纵向速度始终为100 RPM，不调用Chassis_SINAccel或任何斜坡函数；
 * 只有ChassisHeading_Compute()产生新的10ms控制更新时，才通过
 * Chassis_MoveConstant()重新提交四轮恒频STEP命令。
 *
 * IMU未就绪、航向健康检查失败、40°保护线触发、调度超时或任一四轮提交
 * 失败都会立即全停并锁存。正常运行满3秒同样全停，且绝不自动循环。
 */
static void ConstantHold_Service(void)
{
  uint32_t now = HAL_GetTick();
  float heading_w = 0.0f;

  switch ((ConstantHoldState)constant_hold_diag.state)
  {
    case CONSTANT_HOLD_BOOT_SAFE:
      Chassis_Stop();
      constant_hold_diag.state_started_ms = now;
      constant_hold_diag.state = CONSTANT_HOLD_STABILIZE;
      break;

    case CONSTANT_HOLD_STABILIZE:
      Chassis_Stop();
      if ((uint32_t)(now - constant_hold_diag.state_started_ms) >=
          CONSTANT_HOLD_START_TIMEOUT_MS)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_IMU_NOT_READY);
        break;
      }
      if ((uint32_t)(now - constant_hold_diag.state_started_ms) <
          CONSTANT_HOLD_STABILIZE_MS || imu_ms901m_diag.zero_ready == 0U)
      {
        break;
      }
      if (ChassisHeading_ArmCurrent() == 0U)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_HEADING_ARM);
        break;
      }
      if (ChassisHeading_Compute(&heading_w) == 0U)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_HEADING_FAULT);
        break;
      }
      if (Chassis_MoveConstant(0.0f, CONSTANT_HOLD_FORWARD_RPM, heading_w) == 0U)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_MOTOR_SUBMIT);
        break;
      }
      constant_hold_diag.last_heading_w_rpm = heading_w;
      constant_hold_diag.last_applied_control_update =
          chassis_heading_diag.control_updates;
      constant_hold_diag.command_submissions = 1U;
      constant_hold_diag.run_started_ms = now;
      constant_hold_diag.state_started_ms = now;
      constant_hold_diag.state = CONSTANT_HOLD_RUN_ONCE;
      break;

    case CONSTANT_HOLD_RUN_ONCE:
      if ((uint32_t)(now - constant_hold_diag.run_started_ms) >=
          CONSTANT_HOLD_RUN_MS)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_COMPLETE);
        break;
      }
      if (ChassisHeading_Compute(&heading_w) == 0U)
      {
        ConstantHold_Stop(CONSTANT_HOLD_STOP_HEADING_FAULT);
        break;
      }
      if (chassis_heading_diag.control_updates !=
          constant_hold_diag.last_applied_control_update)
      {
        if (Chassis_MoveConstant(0.0f, CONSTANT_HOLD_FORWARD_RPM, heading_w) == 0U)
        {
          ConstantHold_Stop(CONSTANT_HOLD_STOP_MOTOR_SUBMIT);
          break;
        }
        constant_hold_diag.last_heading_w_rpm = heading_w;
        constant_hold_diag.last_applied_control_update =
            chassis_heading_diag.control_updates;
        constant_hold_diag.command_submissions++;
      }
      break;

    case CONSTANT_HOLD_STOP_LATCHED:
    default:
      Chassis_Stop();
      break;
  }
}
#endif

#if !APP_PROFILE_CM_ROUTE_TEST
/** @brief Initialize the selected diagnostic, returning zero on motor initialization failure. */
uint8_t Bench_Init(void)
{
    if (Motor_Init() != HAL_OK) return 0U;
#if APP_PROFILE_STEP_TEST
    StepTest_Init();
#elif APP_PROFILE_IMU_SHORT_REGRESSION
    Motor_StopAll();
    app_runtime_profile_marker = 0x494D5531U;
    ImuMs901m_Init();
#elif APP_PROFILE_CONSTANT_HEADING_HOLD
    Motor_StopAll();
    ImuMs901m_Init();
    ChassisHeading_Init();
    Chassis_Init();
    app_runtime_profile_marker = APP_CONSTANT_HEADING_HOLD_MARKER;
    ConstantHold_Init();
#endif
    return 1U;
}
/** @brief Service one diagnostic; terminal states remain stopped until reset. */
void Bench_Service(void)
{
#if APP_PROFILE_STEP_TEST
    StepTest_Service();
#elif APP_PROFILE_IMU_SHORT_REGRESSION
    Motor_StopAll();
    ImuMs901m_Service();
#elif APP_PROFILE_CONSTANT_HEADING_HOLD
    ImuMs901m_Service();
    ConstantHold_Service();
#endif
}
#endif
