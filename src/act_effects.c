#include "act_effects.h"

static uint8_t clamp_u8(int32_t value)
{
 if (value < 0) return 0;
 if (value > 255) return 255;
 return (uint8_t)value;
}

static uint32_t next_noise(uint32_t state)
{
 if (state == 0) state = UINT32_C(0x6d2b79f5);
 state ^= state << 13;
 state ^= state >> 17;
 state ^= state << 5;
 return state;
}

void act_effect_init(act_effect_processor *processor)
{
 if (!processor) return;
 processor->config = (act_effect_config){
  ACT_EFFECT_BYPASS, 256, 0, false, 8, 0
 };
 processor->noise_state = UINT32_C(0x1a11c0de);
}

bool act_effect_configure(act_effect_processor *processor,
                          const act_effect_config *config)
{
 if (!processor || !config) return false;
 if (config->kind > ACT_EFFECT_INVERT || config->gain_q8 < 0 ||
     config->gain_q8 > 1024 || config->offset < -255 ||
     config->offset > 255 || config->posterize_bits == 0 ||
     config->posterize_bits > 8 || config->noise_amplitude > 127) return false;
 processor->config = *config;
 return true;
}

void act_effect_process(act_effect_processor *processor,
                        const uint8_t input[3], uint8_t output[3])
{
 if (!processor || !input || !output) return;
 int32_t channel[3] = {input[0], input[1], input[2]};
 const act_effect_config *config = &processor->config;

 if (config->monochrome) {
  int32_t luma = (77 * channel[0] + 150 * channel[1] +
                  29 * channel[2] + 128) >> 8;
  channel[0] = luma;
  channel[1] = luma;
  channel[2] = luma;
 }

 for (unsigned i = 0; i < 3; ++i) {
  int32_t value = channel[i];
  switch (config->kind) {
   case ACT_EFFECT_BYPASS:
    break;
   case ACT_EFFECT_CONTRAST:
    value = (((value - 128) * config->gain_q8 + 128) >> 8) +
            128 + config->offset;
    break;
   case ACT_EFFECT_POSTERIZE: {
    uint8_t shift = (uint8_t)(8u - config->posterize_bits);
    value = (value >> shift) << shift;
    if (shift != 0) value |= 1 << (shift - 1u);
    break;
   }
   case ACT_EFFECT_INVERT:
    value = 255 - value;
    break;
  }
  if (config->noise_amplitude != 0) {
   processor->noise_state = next_noise(processor->noise_state);
   uint32_t span = (uint32_t)config->noise_amplitude * 2u + 1u;
   value += (int32_t)(processor->noise_state % span) -
            config->noise_amplitude;
  }
  output[i] = clamp_u8(value);
 }
}
