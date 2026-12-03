#ifndef ACT_EFFECTS_H
#define ACT_EFFECTS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
 ACT_EFFECT_BYPASS = 0,
 ACT_EFFECT_CONTRAST,
 ACT_EFFECT_POSTERIZE,
 ACT_EFFECT_INVERT
} act_effect_kind;

typedef struct {
 act_effect_kind kind;
 int16_t gain_q8;
 int16_t offset;
 bool monochrome;
 uint8_t posterize_bits;
 uint8_t noise_amplitude;
} act_effect_config;

typedef struct {
 act_effect_config config;
 uint32_t noise_state;
} act_effect_processor;

void act_effect_init(act_effect_processor *processor);
bool act_effect_configure(act_effect_processor *processor,
                          const act_effect_config *config);
void act_effect_process(act_effect_processor *processor,
                        const uint8_t input[3], uint8_t output[3]);

#endif
