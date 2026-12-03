#ifndef ACT_CORE_H
#define ACT_CORE_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
#include "act_adc_topology.h"
/* Board RUN_CMD_CTL is ACTIVE HIGH. It is not the active-low TMUX /EN. */
/* Explicit word width: ARM EABI may otherwise store this small enum in a byte. */
typedef uint32_t act_state;
enum { ACT_DISABLED, ACT_ENABLE_GUARD, ACT_REFERENCE_DWELL, ACT_READY, ACT_FAULT };
_Static_assert(ATOMIC_INT_LOCK_FREE==2 && sizeof(act_state)==sizeof(int),
               "Controller state requires lock-free word atomics");
typedef struct {
 void *user;
 void (*run)(void*, bool high);
 void (*stop_acquisition)(void*);
 void (*idle_spi)(void*);
 bool (*write_word)(void*, uint32_t word);
 /* Required for real hardware: timestamp AFTER blocking RUN/SPI callbacks.
    NULL is only suitable for instantaneous simulated callbacks. */
 uint32_t (*now_us)(void*);
} act_io;
typedef struct {
 /* Lock-free state transitions must never overwrite an interrupt-time fault. */
 act_io io; _Atomic act_state state; uint32_t entered_us;
 volatile bool stages_authorized, rails_valid; uint32_t fault_code;
} act_controller;
void act_init(act_controller*, act_io);
void act_authorize_staged_connection(act_controller*, bool s1, bool s2);
bool act_request_enable(act_controller*, uint32_t now_us);
void act_tick(act_controller*, uint32_t now_us, bool both_rails_valid);
void act_fault(act_controller*, uint32_t reason);
void act_disable(act_controller*);
bool act_write_rgb(act_controller*, uint8_t r, uint8_t g, uint8_t b, bool add_noise, uint16_t noise);
uint16_t act_rgb_to_dac(uint8_t);
uint8_t act_adc_to_rgb(uint16_t sample);
/* Version zero is nominal-only. ACTCAL2 rejects unknown ADC topology; neither
   topology nor a nonzero version authenticates unit or measurement provenance. */
#define ACT_CALIBRATION_RECORD_BYTES 64u
typedef struct {
 uint32_t version; uint16_t black[3], white[3];
 uint8_t topology[ACT_ADC_TOPOLOGY_ID_BYTES];
} act_adc_calibration;
bool act_adc_set_calibration(const act_adc_calibration*);
void act_adc_get_calibration(act_adc_calibration*);
uint8_t act_adc_to_rgb_calibrated(const act_adc_calibration*, unsigned channel, uint16_t sample);
bool act_adc_encode_calibration(const act_adc_calibration*, uint8_t record[ACT_CALIBRATION_RECORD_BYTES]);
bool act_adc_decode_calibration(const uint8_t record[ACT_CALIBRATION_RECORD_BYTES], act_adc_calibration*);
/* Conditional all-pot operating envelope, not an unsaturated-accuracy claim.
   Intentional clipping is allowed only in Effects; neutral holds both aux DACs
   at midpoint. Physical analog-pot positions are not measured by firmware. */
#define ACT_DAC_MIDPOINT 2048u
#define ACT_AUX_BUDGET 512u
#define ACT_AUX_STEP 16u
bool act_aux_bounds(int32_t brightness_bias, uint32_t noise_amplitude);
/* Capture coefficients, path and actual aux settings belong to the frame,
   not pending UI settings. Neutral records the requested neutral setup. */
#define ACT_CAPTURE_RECORD_BYTES 80u
enum { ACT_CAPTURE_DIRECT = 1u, ACT_CAPTURE_EFFECTS = 2u, ACT_CAPTURE_NEUTRAL = 3u };
typedef struct {
 uint32_t sequence, width, height, path, noise_amplitude, noise_seed, brightness_code;
 act_adc_calibration calibration;
} act_capture_identity;
bool act_capture_encode(const act_capture_identity*, uint8_t record[ACT_CAPTURE_RECORD_BYTES]);
bool act_capture_decode(const uint8_t record[ACT_CAPTURE_RECORD_BYTES],
                        const uint8_t calibration[ACT_CALIBRATION_RECORD_BYTES], act_capture_identity*);
uint32_t act_dac_word(uint8_t command, uint8_t channel, uint16_t code);
uint16_t act_rgb565(uint8_t r,uint8_t g,uint8_t b);
typedef struct { const uint8_t* data;size_t length;uint32_t width,height,stride,offset;bool top_down; } act_bmp;
bool act_bmp_open(act_bmp*,const uint8_t*,size_t);
bool act_bmp_pixel(const act_bmp*,uint32_t x,uint32_t y,uint8_t rgb[3]);
bool act_bmp_write(uint8_t* dst,size_t capacity,const uint8_t* rgb,uint32_t width,uint32_t height,size_t* written);
#endif
