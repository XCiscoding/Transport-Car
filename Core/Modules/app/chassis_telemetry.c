#include "chassis_telemetry.h"
#include <stdio.h>
#ifndef CHASSIS_TELEMETRY_HOST_TEST
#include "main.h"
#endif
#define CAPACITY 4U
#define LINE_SIZE 512U
#define FIRMWARE "gcs-20261210-v1"
static char lines[CAPACITY][LINE_SIZE];
static uint16_t lengths[CAPACITY], offset;
static uint32_t head, count, segment_index;
volatile uint32_t chassis_telemetry_dropped;
#ifdef CHASSIS_TELEMETRY_HOST_TEST
extern void TelemetryTest_Init(void);
extern uint8_t TelemetryTest_Ready(void);
extern void TelemetryTest_Write(uint8_t byte);
#define PortInit TelemetryTest_Init
#define PortReady TelemetryTest_Ready
#define PortWrite TelemetryTest_Write
#else
/* Reuse existing PC10/UART4 TX-only mapping. No RX, handshake or motor command. */
static void PortInit(void) {
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOC, &gpio);
    UART4->CR1 = UART4->CR2 = UART4->CR3 = 0U;
    UART4->BRR = (HAL_RCC_GetPCLK1Freq() + 57600U) / 115200U;
    UART4->CR1 = USART_CR1_TE | USART_CR1_UE;
}
static uint8_t PortReady(void) { return (UART4->SR & USART_SR_TXE) != 0U; }
static void PortWrite(uint8_t byte) { UART4->DR = byte; }
#endif
void ChassisTelemetry_Init(void) {
    int length;
    head = count = offset = segment_index = chassis_telemetry_dropped = 0U;
    PortInit();
    /* boot=1 is NOT persistent identity. Receiver creates boot_epoch on BOOT. */
    length = snprintf(lines[0], LINE_SIZE,
        "GCS1 {\"v\":1,\"type\":\"boot\",\"boot\":1,\"firmware\":\"" FIRMWARE "\"}\r\n");
    if (length > 0 && length < (int)LINE_SIZE) { lengths[0] = (uint16_t)length; count = 1U; }
}
void ChassisTelemetry_Report(const ChassisTelemetrySegment *s) {
    static const char * const directions[] = {"X+", "X-", "Y+", "Y-"};
    uint32_t index;
    int length;
    if (s == 0 || s->direction > 3U) return;
    segment_index++;
    if (count >= CAPACITY) { chassis_telemetry_dropped++; return; }
    index = (head + count) % CAPACITY;
    length = snprintf(lines[index], LINE_SIZE,
        "GCS1 {\"v\":1,\"type\":\"segment\",\"boot\":1,\"segment\":%lu,\"firmware\":\"" FIRMWARE "\","
        "\"direction\":\"%s\",\"distance_mm\":%lu,\"speed_rpm\":%lu,\"xcal_ppm\":%lu,\"ycal_ppm\":%lu,"
        "\"target_steps\":%lu,\"progress_steps\":%ld,\"steps\":[%ld,%ld,%ld,%ld],"
        "\"stop_reason\":%lu,\"completed\":%s,\"elapsed_ms\":%lu}\r\n",
        (unsigned long)segment_index, directions[s->direction], (unsigned long)s->distance_mm,
        (unsigned long)s->speed_rpm, (unsigned long)s->xcal_ppm, (unsigned long)s->ycal_ppm,
        (unsigned long)s->target_steps, (long)s->progress_steps,
        (long)s->steps[0], (long)s->steps[1], (long)s->steps[2], (long)s->steps[3],
        (unsigned long)s->stop_reason, s->completed ? "true" : "false", (unsigned long)s->elapsed_ms);
    if (length <= 0 || length >= (int)LINE_SIZE) { chassis_telemetry_dropped++; return; }
    lengths[index] = (uint16_t)length;
    count++;
}
/* Main-loop bounded work even when the receiver is absent or UART stalls. */
void ChassisTelemetry_Service(void) {
    uint32_t budget = 16U;
    while (budget-- && count && PortReady()) {
        PortWrite((uint8_t)lines[head][offset++]);
        if (offset == lengths[head]) { offset = 0U; head = (head + 1U) % CAPACITY; count--; }
    }
}
