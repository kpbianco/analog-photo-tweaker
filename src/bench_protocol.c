#include "bench_protocol.h"
#include "app.h"
#include "analog.h"
void app_upload_command(char **v,size_t n,char reply[APP_REPLY]);

static bool equal(const char *a, const char *b)
{
 while (*a != '\0' && *a == *b) { ++a; ++b; }
 return *a == *b;
}
static void append(char *out, size_t *n, const char *s)
{
 while (*s != '\0' && *n < BENCH_REPLY_CAP - 2u) out[(*n)++] = *s++;
 out[*n] = '\0';
}
static void number(char *out, size_t *n, uint32_t v)
{
 char tmp[11]; size_t i = 0u;
 do { tmp[i++] = (char)('0' + v % 10u); v /= 10u; } while (v != 0u);
 while (i != 0u && *n < BENCH_REPLY_CAP - 2u) out[(*n)++] = tmp[--i];
 out[*n] = '\0';
}
static bool parse(const char *s, uint32_t *v)
{
 uint32_t x = 0u;
 if (*s == '\0') return false;
 while (*s != '\0') {
  if (*s < '0' || *s > '9') return false;
  uint32_t digit = (uint32_t)(*s++ - '0');
  if (x > (UINT32_MAX - digit) / 10u) return false;
  x = x * 10u + digit;
 }
 *v = x; return true;
}
static void response(bench_protocol *p, char *out, uint32_t seq,
                     const char *result, uint32_t now)
{
 size_t n = 0u;
 append(out, &n, "ACT1 "); number(out, &n, p->session);
 append(out, &n, " "); number(out, &n, seq);
 append(out, &n, " "); append(out, &n, result);
 append(out, &n, " profile=nucleo_app");
 append(out, &n, " mode=");append(out,&n,app_is_busy()?"busy":"idle");
 append(out, &n, " uptime_ms="); number(out, &n, now);
 append(out, &n, " errors="); number(out, &n, p->errors);
 append(out, &n, analog_run()?" run=1 ":" run=0 "); append(out, &n, p->identity);
 out[n++] = '\n'; out[n] = '\0';
}
static void error(bench_protocol *p, char *out, uint32_t seq, const char *why, uint32_t now)
{
 ++p->errors;
 diag_stop(p->diag); app_host_stop();
 response(p, out, seq, why, now);
}
void bench_init(bench_protocol *p, diag_state *diag, const char *identity)
{
 *p = (bench_protocol){0}; p->diag = diag; p->identity = identity;
}
void bench_transport_fault(bench_protocol *p)
{
 ++p->errors; diag_stop(p->diag); app_host_stop();
 p->used = 0u; p->dropping = true;
 p->session = 0u; p->sequence = 0u;
}
bool bench_poll(bench_protocol *p, uint32_t now, char reply[BENCH_REPLY_CAP])
{
 if (p->used != 0u && (uint32_t)(now - p->started_ms) >= BENCH_LINE_TIMEOUT_MS) {
  p->used = 0u; p->dropping = true;
  error(p, reply, 0u, "ERR timeout", now); return true;
 }
 return false;
}
static void command(bench_protocol *p, uint32_t now, char *reply)
{
 char *tokens[16]; size_t count = 0u;
 tokens[count++] = p->line;
 for (char *s = p->line; *s != '\0'; ++s) {
  if (*s == ' ') {
   *s = '\0';
   if (count == 16u || s[1] == '\0' || s[1] == ' ') {
    error(p, reply, 0u, "ERR syntax", now); return;
   }
   tokens[count++] = s + 1;
  }
 }
 if (count == 1u && equal(tokens[0], "STOP")) {
  diag_stop(p->diag); app_host_stop(); response(p, reply, 0u, "OK stopped", now); return;
 }
 uint32_t session = 0u, seq = 0u;
 if (count == 2u && equal(tokens[0], "HELLO") && parse(tokens[1], &session) && session != 0u) {
  diag_stop(p->diag); app_host_stop();
  if (session == p->session) {
   response(p, reply, 0u, "OK hello", now); return;
  }
  p->session = session; p->sequence = 0u;
  response(p, reply, 0u, "OK hello", now); return;
 }
 if (count < 3u || !parse(tokens[0], &session) || !parse(tokens[1], &seq)) {
  error(p, reply, 0u, "ERR syntax", now); return;
 }
 if (p->session == 0u || session != p->session) {
  error(p, reply, seq, "ERR session", now); return;
 }
 if (seq == 0u || seq <= p->sequence) {
  error(p, reply, seq, "ERR stale", now); return;
 }
 p->sequence = seq; /* Even a rejected request consumes its sequence number. */
 if (count == 3u && (equal(tokens[2], "ID") || equal(tokens[2], "STATUS"))) {
  response(p, reply, seq, "OK status", now); return;
 }
 if (count == 3u && equal(tokens[2], "STOP")) {
  diag_stop(p->diag); app_host_stop(); response(p, reply, seq, "OK stopped", now); return;
 }
 char result[APP_REPLY];
 app_upload_command(tokens+2u,count-2u,result);
 if(result[0]=='E'){++p->errors;app_host_stop();}
 response(p,reply,seq,result,now);

}
bool bench_feed(bench_protocol *p, uint8_t byte, uint32_t now, char reply[BENCH_REPLY_CAP])
{
 /* Check expiry here too: a delayed newline cannot execute an expired command. */
 if (bench_poll(p, now, reply)) {
  if (byte == '\n') p->dropping = false;
  return true;
 }
 if (p->dropping) {
  if (byte == '\n') p->dropping = false;
  return false;
 }
 if (byte == '\n') {
  if (p->used == 0u) return false;
  /* Accept one trailing CR only, never strip embedded control characters. */
  if (p->line[p->used - 1u] == '\r') --p->used;
  p->line[p->used] = '\0'; p->used = 0u;
  command(p, now, reply); return true;
 }
 if ((byte < 32u && byte != '\r') || byte > 126u || p->used >= BENCH_LINE_CAP - 1u) {
  p->used = 0u; p->dropping = true;
  error(p, reply, 0u, "ERR framing", now); return true;
 }
 if (p->used == 0u) p->started_ms = now;
 p->line[p->used++] = (char)byte;
 return false;
}
