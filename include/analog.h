#ifndef APP_ANALOG_H
#define APP_ANALOG_H
#include <stdbool.h>
#include "analog_topology.h"
#include <stdint.h>
#include <stddef.h>
#define ANALOG_PHASES 5u
#define ANALOG_SWEEP_PHASES 13u
#define ANALOG_COUNT 32u
void analog_init(void);
void analog_stop(void);
void analog_tick(uint32_t now);
bool analog_busy(void);
bool analog_command(char **v,size_t n,char *reply,size_t cap,bool app_busy);
/* Queue channel D for subsequent starts, including recovery; no SPI here.
   Accepted only while idle. Stop/arm/calibration do not clear this setting. */
bool analog_set_brightness(uint16_t code);
bool analog_external_begin(void);
bool analog_external_row_begin(const uint8_t rgb[3]);
bool analog_external_pixel(const uint8_t rgb[3],uint16_t raw[3],uint8_t out[3]);
void analog_external_end(void);
bool analog_run(void);
const char *analog_render_path(void);
/* Hardware layer: all stimulus is input-mode weak pull-up; no output drive. */
bool analog_hw_adc_start(void);
bool analog_hw_external_adc_start(void);
bool analog_hw_row_begin(const uint8_t rgb[3]);
bool analog_hw_output_probe_start(unsigned mask);
bool analog_hw_reference_start(void);
bool analog_hw_reference_read(uint16_t *raw);
uint16_t analog_hw_reference_cal(void);
bool analog_hw_adc_read(uint16_t raw[3]);
void analog_hw_stop(void);
void analog_hw_pull(int lane);
void analog_hw_pull_mask(unsigned mask);
unsigned analog_hw_signals(void);
unsigned analog_hw_cache_flags(void);
bool analog_hw_uid_matches(const char *uid);
bool analog_hw_effects_start(bool bypass,uint16_t brightness);
/* Set only before the first pixel; OFF is the default on every start. */
bool analog_hw_noise(unsigned level);
bool analog_hw_effects_pixel(const uint8_t rgb[3],uint16_t raw[3],uint32_t quiet);
bool analog_hw_run(void);
uint32_t analog_hw_fault(void);
/* Software timer intervals; ADC read completion is not sample aperture. */
typedef struct {uint32_t pixels,read_min[3],read_max[3],period_min,period_max,rows,within_count,within_min,within_max,within_sum,near100,near150;} analog_timing;
void analog_hw_timing(analog_timing *out);
#endif
