#ifndef ACT_TARGET_H
#define ACT_TARGET_H

#include "act_effects.h"
#include "act_core.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ACT_FRAME_WIDTH 320u
#define ACT_FRAME_HEIGHT 240u
#define ACT_FRAME_RGB_BYTES (ACT_FRAME_WIDTH * ACT_FRAME_HEIGHT * 3u)
#define ACT_BMP_MAX_BYTES (54u + ACT_FRAME_RGB_BYTES + ACT_CALIBRATION_RECORD_BYTES + ACT_CAPTURE_RECORD_BYTES)
#define ACT_BYPASS_PERIOD_US 100u
#define ACT_EFFECT_PERIOD_US 200u
/* DEC-024: conservative microsecond ticks. Physical tick = 72/fHSI.
   62..66 MHz is a planning envelope requiring bench qualification. */
#define ACT_TIMER_PRESCALER 71u
/* >=25 physical us from completed DAC update under the conditional full-chain
   settling model. Strict deadline comparison retains an additional tick. */
#define ACT_SETTLE_GUARD_TICKS 24u
/* 100000 ticks are >=109089 physical us after worst counter phase at66MHz.
   Qualification observes UI_VALID; it is not an independent rail measurement. */
#define ACT_UI_VALID_TICKS 100000u

typedef enum {
 ACT_HW_OK = 0,
 ACT_HW_CLOCK_TIMEOUT = 1,
 ACT_HW_ADC_TIMEOUT = 2,
 ACT_HW_DMA_ERROR = 3,
 ACT_HW_DAC_TIMEOUT = 4,
 ACT_HW_UI_TIMEOUT = 5,
 ACT_HW_SD_ERROR = 6,
 ACT_HW_DEADLINE_MISS = 7,
 ACT_HW_POWER_LOSS = 8,
 ACT_HW_CONTROL_GAP = 9,
 ACT_HW_CONTROL_OVERFLOW = 10,
 ACT_HW_ANALOG_DOMAIN = 11
} act_hw_fault;

typedef struct {
 volatile uint32_t hw_fault;
 volatile uint32_t processed_samples;
 volatile uint32_t dma_errors;
 volatile uint32_t deadline_misses;
 volatile uint32_t max_sample_service_us;
 volatile uint32_t last_sample_service_us;
 volatile uint32_t frame_sequence;
 volatile uint32_t last_sd_result;
 volatile uint32_t adc_calibration_version; /* 0 = nominal, not measured. */
 volatile uint32_t capture_path, capture_calibration_version;
 volatile bool capture_valid;
 volatile bool s1_confirmed;
 volatile bool s2_confirmed;
 volatile bool ui_power_confirmed;
 volatile bool ui_rail_qualified, ui_loss_latched, ui_shutdown_pending;
 volatile bool lcd_initialized;
 volatile bool sd_mounted;
 volatile bool acquisition_running;
 volatile bool ready_loss_latched;
 volatile bool input_stop_pending;
} act_target_status;

bool act_hw_init(void);
void act_hw_force_safe(void);
uint32_t act_time_us(void);
void act_delay_us(uint32_t delay_us);
bool act_cca_ready(void);
void act_run_set(bool high);
void act_bypass_select(bool bypass);
bool act_dac_write_word(uint32_t word);
void act_dac_idle(void);
bool act_adc_start(uint32_t period_us);
void act_adc_stop(void);
void act_set_adc_callback(void (*callback)(const uint16_t samples[3]));

bool act_lcd_init(void);
bool act_ui_bus_enable(void);
bool act_ui_power_ready(void);
/* Only called after the explicit user confirmation and application guards. */
bool act_ui_power_arm(void);
bool act_lcd_fill(uint16_t rgb565);
bool act_lcd_blit_rgb888(const uint8_t *rgb, uint32_t width, uint32_t height);
bool act_lcd_blit_capture(const uint16_t *raw, const act_capture_identity *identity);
/* Uppercase 5x7 status text; one 8-pixel-high line, maximum 53 columns. */
bool act_lcd_text_line(unsigned row, const char *text, uint16_t color);

bool act_storage_mount(void);
bool act_storage_unmount(void);
/* Foreground service point during CPU-only BMP encoding/CRC. False cancels. */
bool act_storage_service(void);
bool act_storage_save_next_bmp(char name[13], const uint8_t *rgb,
                              uint32_t width, uint32_t height, uint32_t scale);
bool act_storage_load_bmp(const char *path, uint8_t *rgb,
                          uint32_t *width, uint32_t *height);
bool act_storage_save_bmp(const char *path, const uint8_t *rgb,
                          uint32_t width, uint32_t height);
bool act_storage_save_capture(const char *, const uint16_t *, const act_capture_identity *);
bool act_storage_load_calibration(const char *path, act_adc_calibration *out);
#define ACT_IMAGE_NAME_BYTES 13u
#define ACT_IMAGE_LIST_CAPACITY 32u
bool act_storage_list_images(char names[ACT_IMAGE_LIST_CAPACITY][ACT_IMAGE_NAME_BYTES],
                             unsigned *count, bool *truncated);

bool act_target_confirm_s1(bool confirmed);
bool act_target_confirm_s2(bool confirmed);
bool act_target_confirm_ui_power(bool confirmed);
bool act_target_request_run(void);
void act_target_stop(void);
bool act_target_set_analog(bool bypass, uint16_t noise_amplitude);
typedef struct {
 uint32_t path;
 int32_t brightness_bias;
 uint32_t noise_amplitude;
} act_analog_settings;
/* Foreground pending settings only; never DAC/RUN writes. Auxiliary staging
   during a capture applies to the next explicit run. Mode change is idle-only. */
bool act_target_set_mode(uint32_t path);
bool act_target_set_aux(int32_t brightness_bias, uint32_t noise_amplitude);
void act_target_get_analog(act_analog_settings *out);
bool act_target_load_image(const char *path);
bool act_target_load_calibration(const char *path);
bool act_target_save_capture(const char *path);
bool act_target_show_source(void);
bool act_target_show_capture(void);
bool act_target_list_images(char names[ACT_IMAGE_LIST_CAPACITY][ACT_IMAGE_NAME_BYTES],
                            unsigned *count, bool *truncated);
bool act_target_busy(void);
bool act_target_faulted(void);
const act_target_status *act_target_get_status(void);
const uint16_t *act_target_raw_capture(void);
bool act_target_capture_identity(act_capture_identity *out);

#endif
