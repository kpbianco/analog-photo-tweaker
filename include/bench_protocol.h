#ifndef ACT_BENCH_PROTOCOL_H
#define ACT_BENCH_PROTOCOL_H
#include "diagnostic_logic.h"
#include <stddef.h>
#define BENCH_LINE_CAP 320u
#define BENCH_REPLY_CAP 768u
#define BENCH_LINE_TIMEOUT_MS 250u
typedef struct {
 char line[BENCH_LINE_CAP];
 size_t used;
 uint32_t session, sequence, started_ms, errors;
 bool dropping;
 diag_state *diag;
 const char *identity;
} bench_protocol;
void bench_init(bench_protocol *p, diag_state *diag, const char *identity);
/* At most one complete response per byte. No allocation or peripheral access. */
bool bench_feed(bench_protocol *p, uint8_t byte, uint32_t now, char reply[BENCH_REPLY_CAP]);
bool bench_poll(bench_protocol *p, uint32_t now, char reply[BENCH_REPLY_CAP]);
void bench_transport_fault(bench_protocol *p);
#endif
