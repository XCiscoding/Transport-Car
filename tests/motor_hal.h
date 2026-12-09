#pragma once
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
typedef struct { uint32_t pins, MODER, AFR[2], ODR, IDR; } GPIO_TypeDef;
typedef struct { uint32_t ARR,CCR1,CNT,SR,DIER,CR1,CCER,CCMR1,PSC; } TIM_TypeDef;
typedef struct { uint32_t Prescaler,CounterMode,Period,ClockDivision,AutoReloadPreload; } TIM_Init;
typedef struct { TIM_TypeDef *Instance; TIM_Init Init; } TIM_HandleTypeDef;
typedef struct { uint32_t OCMode,Pulse,OCPolarity,OCFastMode; } TIM_OC_InitTypeDef;
typedef struct { uint32_t Pin,Mode,Pull,Speed,Alternate; } GPIO_InitTypeDef;
typedef struct { uint32_t CFGR; } RCC_TypeDef;
extern uint32_t fake_gpio_delayed_readback;
extern GPIO_TypeDef fake_gpio[5];
extern TIM_TypeDef fake_tim[4];
extern RCC_TypeDef fake_rcc;
extern uint32_t fake_starts,fake_stops,fake_gpio_writes,fake_ug,fake_counter_resets,fake_primask;
#define GPIOA (&fake_gpio[0])
#define GPIOB (&fake_gpio[1])
#define GPIOC (&fake_gpio[2])
#define GPIOD (&fake_gpio[3])
#define GPIOE (&fake_gpio[4])
#define TIM2 (&fake_tim[0])
#define TIM3 (&fake_tim[1])
#define TIM4 (&fake_tim[2])
#define TIM5 (&fake_tim[3])
#define RCC (&fake_rcc)
#define RCC_CFGR_PPRE1 7U
#define RCC_HCLK_DIV1 0U
#define TIM_CHANNEL_1 1U
#define TIM_IT_UPDATE 1U
#define TIM_FLAG_UPDATE 1U
#define TIM_EVENTSOURCE_UPDATE 1U
#define RESET 0U
#define __HAL_TIM_SET_AUTORELOAD(t,v) ((t)->Instance->ARR=(v))
#define __HAL_TIM_SET_COMPARE(t,c,v) ((void)(c),(t)->Instance->CCR1=(v))
#define __HAL_TIM_SET_COUNTER(t,v) ((t)->Instance->CNT=(v),fake_counter_resets++)
#define __HAL_TIM_ENABLE_IT(t,v) ((t)->Instance->DIER|=(v))
#define __HAL_TIM_DISABLE_IT(t,v) ((t)->Instance->DIER&=~(v))
#define __HAL_TIM_CLEAR_FLAG(t,v) ((t)->Instance->SR&=~(v))
#define __HAL_TIM_CLEAR_IT(t,v) ((t)->Instance->SR&=~(v))
#define __HAL_TIM_GET_FLAG(t,v) ((t)->Instance->SR&(v))
#define __HAL_TIM_GET_IT_SOURCE(t,v) ((t)->Instance->DIER&(v))
/* Match the real HAL: an enabled output prevents disabling CEN. */
#define __HAL_TIM_DISABLE(t) do { \
  if (((t)->Instance->CCER & (0x1111U | 0x0444U)) == 0U) \
    (t)->Instance->CR1 &= ~1U; \
} while (0)
/** @brief Fake clock source; timer prescaler is still computed by real motor.c. */
static inline uint32_t HAL_RCC_GetPCLK1Freq(void) { return 42000000U; }
/** @brief Track GPIO writes so repeated enable/disable cannot hide in a passing test. */
static inline void HAL_GPIO_WritePin(GPIO_TypeDef *p,uint16_t pins,GPIO_PinState state)
{ fake_gpio_writes++; if(state) p->pins|=pins; else p->pins&=~pins; p->ODR=p->pins; if(!fake_gpio_delayed_readback) p->IDR=p->pins; }
/** @brief Stub only electrical pin configuration. */
static inline void HAL_GPIO_Init(GPIO_TypeDef *p,GPIO_InitTypeDef *c) {
  for(unsigned bit=0;bit<16;bit++) if(c->Pin & (1U<<bit)) {
    p->MODER=(p->MODER & ~(3U<<(bit*2))) | (c->Mode<<(bit*2));
    unsigned shift=(bit%8)*4;
    p->AFR[bit/8]=(p->AFR[bit/8] & ~(15U<<shift)) | (c->Alternate<<shift);
  }
}
/** @brief Set the fake timer's initial period. */
static inline HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *t) { t->Instance->ARR=t->Init.Period; t->Instance->PSC=t->Init.Prescaler; return HAL_OK; }
/** @brief Stub fixed PWM mode configuration. */
static inline HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *t,TIM_OC_InitTypeDef *c,uint32_t channel)
{ (void)c;(void)channel; t->Instance->CCMR1=0x68U; return HAL_OK; }
/** @brief Count starts; continuous updates must not call this again. */
static inline HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *t,uint32_t c)
{ (void)c; fake_starts++; t->Instance->CR1=1; t->Instance->CCER=1; return HAL_OK; }
/** @brief Count stops; continuous updates must not call this again. */
static inline HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *t,uint32_t c)
{ (void)c; fake_stops++; t->Instance->CR1=0; t->Instance->CCER=0; return HAL_OK; }
/** @brief Count software update events separately from natural hardware rollover. */
static inline HAL_StatusTypeDef HAL_TIM_GenerateEvent(TIM_HandleTypeDef *t,uint32_t e)
{ (void)t;(void)e;fake_ug++;return HAL_OK; }
/** @brief Stub NVIC configuration. */
static inline void HAL_NVIC_SetPriority(int irq,int p,int s) { (void)irq;(void)p;(void)s; }
/** @brief Stub NVIC enable. */
static inline void HAL_NVIC_EnableIRQ(int irq) { (void)irq; }
/** @brief Model nested critical-section restoration. */
static inline uint32_t __get_PRIMASK(void) { return fake_primask; }
/** @brief Model interrupt masking. */
static inline void __disable_irq(void) { fake_primask=1U; }
/** @brief Model interrupt unmasking. */
static inline void __enable_irq(void) { fake_primask=0U; }
#define GPIO_PIN_0 (1U<<0)
#define GPIO_PIN_1 (1U<<1)
#define GPIO_PIN_2 (1U<<2)
#define GPIO_PIN_5 (1U<<5)
#define GPIO_PIN_6 (1U<<6)
#define GPIO_PIN_7 (1U<<7)
#define GPIO_PIN_8 (1U<<8)
#define GPIO_PIN_12 (1U<<12)
#define GPIO_PIN_13 (1U<<13)
#define GPIO_PIN_14 (1U<<14)
#define TIM2_IRQn 2
#define GPIO_AF1_TIM2 1
#define TIM3_IRQn 3
#define GPIO_AF2_TIM3 2
#define TIM4_IRQn 4
#define GPIO_AF3_TIM4 4
#define TIM5_IRQn 5
#define GPIO_AF4_TIM5 5
#define GPIO_AF2_TIM4 2U
#define GPIO_AF2_TIM5 2U
#define TIM_COUNTERMODE_UP 0U
#define TIM_CLOCKDIVISION_DIV1 0U
#define TIM_AUTORELOAD_PRELOAD_ENABLE 0U
#define TIM_OCMODE_PWM1 0U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCFAST_DISABLE 0U
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_HIGH 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOC_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM2_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM3_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM5_CLK_ENABLE() ((void)0)
