#ifndef ACT_BENCH_UART_H
#define ACT_BENCH_UART_H
#include "bench_protocol.h"
void bench_uart_init(void);
void bench_uart_service(bench_protocol *p, uint32_t now);
#endif
