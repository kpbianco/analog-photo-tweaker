#include "diagnostic_logic.h"
void diag_stop(diag_state *s)
{
 s->mode = DIAG_IDLE;
 s->released = 0u; /* Require a new release before USER can restart a test. */
}
bool diag_start(diag_state *s, uint32_t now_ms, uint8_t mode, uint32_t duration_ms)
{
 if (mode < DIAG_SCLK || mode > DIAG_SYNC || duration_ms == 0u || duration_ms > 10000u)
  return false;
 s->mode = mode;
 s->mode_since = now_ms;
 s->duration_ms = duration_ms;
 return true;
}
void diag_step(diag_state *s, uint32_t now_ms, bool pressed)
{
 uint8_t raw = pressed ? 1u : 0u;
 if (raw != s->raw) { s->raw = raw; s->raw_since = now_ms; }
 if ((uint32_t)(now_ms - s->raw_since) >= 30u) {
  if (s->raw == 0u) s->released = 1u;
  if (s->raw != s->stable) {
   s->stable = s->raw;
   if (s->stable != 0u && s->released != 0u) {
    s->released = 0u;
    s->mode = (uint8_t)((s->mode + 1u) % 4u);
    s->mode_since = now_ms;
    s->duration_ms = 10000u;
    ++s->presses;
   }
  }
 }
 if (s->mode != DIAG_IDLE && (uint32_t)(now_ms - s->mode_since) >=
     (s->duration_ms != 0u ? s->duration_ms : 10000u))
  s->mode = DIAG_IDLE;
}
