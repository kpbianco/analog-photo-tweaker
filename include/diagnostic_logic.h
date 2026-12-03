#ifndef ACT_DIAGNOSTIC_LOGIC_H
#define ACT_DIAGNOSTIC_LOGIC_H
#include <stdbool.h>
#include <stdint.h>
enum { DIAG_IDLE, DIAG_SCLK, DIAG_MOSI, DIAG_SYNC };
typedef struct {
 uint32_t raw_since, mode_since, presses, duration_ms;
 uint8_t raw, stable, released, mode;
} diag_state;
void diag_step(diag_state *s, uint32_t now_ms, bool pressed);
bool diag_start(diag_state *s, uint32_t now_ms, uint8_t mode, uint32_t duration_ms);
void diag_stop(diag_state *s);
#endif
