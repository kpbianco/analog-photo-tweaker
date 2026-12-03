#ifndef ACT_BRIGHTNESS_H
#define ACT_BRIGHTNESS_H
#include <stdint.h>
/* DAC7568 channel D, nominal 2.5 V range; independent of channel E noise.
   Symmetric +/-1352 codes: approximately 66% of the midpoint-to-endpoint
   range, nominal +/-0.175573 V added at each RGB summing output.
   Preset zero is the volatile application-startup default. */
#define BRIGHTNESS_PRESETS 3u
static inline uint16_t brightness_code(unsigned preset)
{return preset==1u?3400u:preset==2u?696u:2048u;}
static inline const char *brightness_name(unsigned preset)
{return preset==1u?"Brighter":preset==2u?"Darker":"Neutral";}
#endif
