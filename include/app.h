#ifndef NUCLEO_APP_H
#define NUCLEO_APP_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#define APP_WIDTH 320u
#define APP_HEIGHT 240u
#define APP_BYTES (APP_WIDTH*APP_HEIGHT*3u)
#define APP_RAW_SAMPLES (160u*120u*3u)
#define APP_REPLY 768u
void app_init(void);
void app_tick(uint32_t now_ms);
void app_stop(void);
/* Explicit diagnostic takeover stops the autonomous owner until DEMO_START. */
void app_host_stop(void);
bool app_demo_start(void);
void app_command(char **argv,size_t argc,char result[APP_REPLY]);
void app_summary(char *out,size_t cap);
bool app_cancelled(void);
bool app_ui_allowed(void);
bool app_is_busy(void);
void app_ui_lost(void);
void app_button(void);
void app_button_long(void); /* Host/test fresh-capture API; no longer USER hold. */
void app_button_double(void);
void app_button_triple(void);
void app_button_noise_step(void);
void app_button_noise_commit(void);
uint32_t app_crc(const uint8_t *data,size_t n);
bool act_lcd_blit_rgb888_2x(const uint8_t *rgb,uint32_t width,uint32_t height);
bool act_lcd_blit_rgb888_scaled(const uint8_t *rgb,uint32_t width,uint32_t height,uint32_t scale);
bool act_lcd_blit_rgb888_rows(const uint8_t *rgb,uint32_t width,uint32_t height,uint32_t scale,uint32_t first,uint32_t rows);
/* Platform operations; portable tests supply explicit simulated implementations. */
uint32_t platform_ms(void);
void platform_poll(void);
bool platform_loop_start(void);
uint32_t platform_loop_fault(void);
bool platform_loop_sample(uint16_t code,uint16_t *raw);
void platform_loop_stop(void);
bool platform_ui_arm(void);
void platform_ui_off(void);
#endif
