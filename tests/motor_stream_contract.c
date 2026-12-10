#include "motor.h"
#include "motor_board_config.h"
#include <assert.h>
#include <math.h>
uint32_t fake_gpio_delayed_readback;
GPIO_TypeDef fake_gpio[5];
TIM_TypeDef fake_tim[4];
RCC_TypeDef fake_rcc;
uint32_t fake_starts,fake_stops,fake_gpio_writes,fake_ug,fake_counter_resets,fake_primask;
void TIM2_IRQHandler(void);
void TIM3_IRQHandler(void);
void TIM4_IRQHandler(void);
void TIM5_IRQHandler(void);
/** @brief Verify actual motor.c keeps an existing PWM stream continuous. */
int main(void)
{
    assert(Motor_Init()==HAL_OK);
    fake_gpio_delayed_readback=1U; /* EN input synchronizer has not caught up. */
    assert(Motor_SetFourRpm(25,25,25,25)==HAL_OK);
    assert(fake_starts==4);
    assert(sizeof(MotorOutputDiagnostics)==120U);
    for(int i=0;i<4;i++) {
      assert(motor_output_diag[i].start_count==1U);
      assert(motor_output_diag[i].fault_bits==0U);
      assert(motor_output_diag[i].first_start.ccer==1U);
      assert(motor_output_diag[i].first_start.enable_odr==1U);
      assert(motor_output_diag[i].first_start.enable_idr==0U);
    }
    fake_gpio_delayed_readback=0U;
    for(int i=0;i<5;i++) fake_gpio[i].IDR=fake_gpio[i].ODR;
    GPIOA->IDR |= GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_0;
    GPIOD->IDR |= GPIO_PIN_12;
    Motor_ServiceDiagnostics();
    GPIOA->IDR &= ~(GPIO_PIN_5|GPIO_PIN_6|GPIO_PIN_0);
    GPIOD->IDR &= ~GPIO_PIN_12;
    Motor_ServiceDiagnostics();
    for(int i=0;i<4;i++) {
      assert(motor_output_diag[i].step_high_samples!=0U);
      assert(motor_output_diag[i].step_low_samples!=0U);
    }
    uint32_t starts=fake_starts,stops=fake_stops,writes=fake_gpio_writes,ug=fake_ug,resets=fake_counter_resets;
    for(int i=0;i<4;i++) fake_tim[i].CNT=37U;
    assert(Motor_SetFourRpm(20,21,22,23)==HAL_OK);
    assert(fake_starts==starts && fake_stops==stops);
    assert(fake_gpio_writes==writes && fake_ug==ug && fake_counter_resets==resets);
    for(int i=0;i<4;i++) assert(fake_tim[i].CNT==37U && fake_tim[i].CR1==1U);
    assert(fake_tim[0].ARR==937U);
    fake_tim[0].SR=TIM_FLAG_UPDATE;
    TIM2_IRQHandler();
    int32_t steps[4];
    Motor_GetSignedStepSnapshot(steps);
    assert(steps[0]==1 && fake_primask==0U);
    fake_primask=1U;
    Motor_GetSignedStepSnapshot(steps);
    assert(fake_primask==1U);
    fake_primask=0;
    fake_tim[0].CCER=0U; /* Timer interrupts alone must not hide a disabled output channel. */
    GPIOA->MODER &= ~(3U<<12); /* M2 STEP is no longer alternate-function. */
    GPIOE->IDR &= ~GPIO_PIN_7; /* M3 EN requested high but actually read low. */
    Motor_ServiceDiagnostics();
    assert(motor_output_diag[0].fault_bits==2U);
    assert(motor_output_diag[1].fault_bits==8U);
    assert(motor_output_diag[2].fault_bits==32U);
    assert(motor_output_diag[3].fault_bits==0U);
    assert(motor_output_diag[0].first_fault.ccer==0U);
    assert(Motor_SetFourRpm(20,-21,22,23)==HAL_ERROR);
    assert(motor_output_diag[0].fault_bits==2U); /* Stop retains the fault evidence. */
    assert(motor_output_diag[0].first_start.ccer==1U);
    GPIOA->MODER |= 2U<<12;
    for(int i=0;i<4;i++) assert(fake_tim[i].CR1==0U);
    assert(Motor_SetFourRpm(0,0,0,0)==HAL_OK);
    assert(Motor_SetFourRpm(-20,-20,-20,-20)==HAL_OK);
    starts=fake_starts; stops=fake_stops; writes=fake_gpio_writes;
    assert(Motor_SetRpm(MOTOR_ID_1,-15)==HAL_OK);
    assert(fake_starts==starts && fake_stops==stops && fake_gpio_writes==writes);
    assert(Motor_SetFourRpm(NAN,-20,-20,-20)==HAL_ERROR);
    for(int i=0;i<4;i++) assert(fake_tim[i].CR1==0U);
    assert(Motor_SetRpm(MOTOR_ID_1,INFINITY)==HAL_ERROR);
    /* Exercise the real limit IRQ: PWM, counter, update IRQ and EN must stop. */
    void (*irq[4])(void) = {TIM2_IRQHandler, TIM3_IRQHandler, TIM4_IRQHandler, TIM5_IRQHandler};
    GPIO_TypeDef *en_port[4] = {MOTOR1_EN_PORT, MOTOR2_EN_PORT, MOTOR3_EN_PORT, MOTOR4_EN_PORT};
    uint16_t en_pin[4] = {MOTOR1_EN_PIN, MOTOR2_EN_PIN, MOTOR3_EN_PIN, MOTOR4_EN_PIN};
    for (int i=0; i<4; ++i) {
      Motor_ResetStepCount((MotorId)i);
      Motor_SetStepLimit((MotorId)i, 2U);
    }
    assert(Motor_SetFourRpm(25,25,25,25)==HAL_OK);
    TIM_HandleTypeDef probe = {.Instance=&fake_tim[0]};
    __HAL_TIM_DISABLE(&probe);
    assert((fake_tim[0].CR1 & 1U)!=0U); /* Check the genuine HAL precondition. */
    for (int i=0; i<4; ++i) {
      fake_tim[i].SR=TIM_FLAG_UPDATE;
      irq[i]();
      assert(Motor_GetStepCount((MotorId)i)==1U);
      assert((fake_tim[i].CR1 & 1U)!=0U);
      fake_tim[i].SR=TIM_FLAG_UPDATE;
      irq[i]();
      assert(Motor_GetStepCount((MotorId)i)==2U);
      assert((fake_tim[i].CR1 & 1U)==0U);
      assert((fake_tim[i].CCER & 1U)==0U);
      assert((fake_tim[i].DIER & TIM_IT_UPDATE)==0U);
      assert((en_port[i]->ODR & en_pin[i])==0U);
      fake_tim[i].SR=TIM_FLAG_UPDATE;
      irq[i]();
      assert(Motor_GetStepCount((MotorId)i)==2U);
      Motor_SetStepLimit((MotorId)i, 0U);
      Motor_ResetStepCount((MotorId)i);
      assert(Motor_SetRpm((MotorId)i,-15.0f)==HAL_OK);
      fake_tim[i].SR=TIM_FLAG_UPDATE;
      irq[i]();
      assert(Motor_GetSignedStepCount((MotorId)i)==-1);
      Motor_Stop((MotorId)i);
    }
    /* Repeated low-speed commands must retain timer phase, including the 1 RPM tail. */
    Motor_StopAll();
    assert(Motor_SetFourRpm(0.4f,0.4f,0.4f,0.4f)==HAL_OK);
    starts=fake_starts; stops=fake_stops; ug=fake_ug; resets=fake_counter_resets;
    for(int i=0;i<4;i++) fake_tim[i].CNT=9000U;
    assert(Motor_SetFourRpm(0.8f,0.8f,0.8f,0.8f)==HAL_OK);
    assert(Motor_SetFourRpm(1.0f,1.0f,1.0f,1.0f)==HAL_OK);
    assert(fake_starts==starts && fake_stops==stops && fake_ug==ug && fake_counter_resets==resets);
    for(int i=0;i<4;i++) assert(fake_tim[i].CNT==9000U && fake_tim[i].ARR==18749U);
    Motor_StopAll();
    return 0;
}
