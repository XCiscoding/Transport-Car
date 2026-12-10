#ifndef CHASSIS_TELEMETRY_H
#define CHASSIS_TELEMETRY_H
#include <stdint.h>
typedef struct {
    uint32_t direction, distance_mm, speed_rpm, xcal_ppm, ycal_ppm;
    uint32_t target_steps, stop_reason, completed, elapsed_ms;
    int32_t progress_steps, steps[4];
} ChassisTelemetrySegment;
extern volatile uint32_t chassis_telemetry_dropped;
void ChassisTelemetry_Init(void);
void ChassisTelemetry_Service(void);
void ChassisTelemetry_Report(const ChassisTelemetrySegment *segment);
#endif
