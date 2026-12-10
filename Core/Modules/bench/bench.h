#ifndef BENCH_H
#define BENCH_H
#include <stdint.h>
/** @brief Initialize one selected diagnostic; return zero on initialization failure. */
uint8_t Bench_Init(void);
/** @brief Advance one selected diagnostic without automatic restart. */
void Bench_Service(void);
#endif
