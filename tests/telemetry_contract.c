#include "chassis_telemetry.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <io.h>
#include <fcntl.h>
#endif
static uint8_t ready = 1U, silent;
static unsigned writes;
void TelemetryTest_Init(void) {}
uint8_t TelemetryTest_Ready(void) { return ready; }
void TelemetryTest_Write(uint8_t byte) { writes++; if (!silent) putchar(byte); }
static void drain(void) {
    for (unsigned i = 0; i < 200U; i++) {
        unsigned before = writes;
        ChassisTelemetry_Service();
        assert(writes-before <= 16U);
    }
}
int main(int argc, char **argv) {
#ifdef _WIN32
    _setmode(_fileno(stdout), _O_BINARY);
#endif
    ChassisTelemetrySegment s = {.direction=0U,.distance_mm=200U,.speed_rpm=25U,
        .xcal_ppm=850000U,.ycal_ppm=900000U,.target_steps=1732U,
        .progress_steps=1733,.steps={1733,-1733,-1733,1733},
        .stop_reason=1U,.completed=1U,.elapsed_ms=4000U};
    if (argc > 1 && strcmp(argv[1],"overflow")==0) {
        silent=1U;ChassisTelemetry_Init();
        for (unsigned i=0;i<10U;i++) ChassisTelemetry_Report(&s);
        assert(chassis_telemetry_dropped==7U);
        drain(); return 0;
    }
    ChassisTelemetry_Init();
    ready=0U;
    for(unsigned i=0;i<1000U;i++)ChassisTelemetry_Service();
    assert(writes==0U);
    ready=1U;drain();
    ChassisTelemetry_Report(0);
    ChassisTelemetry_Report(&s);drain();
    s.direction=3U;s.stop_reason=7U;s.completed=0U;s.progress_steps=-42;
    ChassisTelemetry_Report(&s);drain();
    ChassisTelemetry_Init();ChassisTelemetry_Report(&s);drain();
    return 0;
}
