#ifndef ACT_GRAIN_H
#define ACT_GRAIN_H
#include <stdint.h>
/* Shared-channel grain: sum of 12 uniforms, approximately Gaussian, bounded.
   Pure pixel-index function: same seed/pixel across rows, sweeps and saves.
   DAC E stays in 512..3584 even at HIGH; OFF is exactly midpoint 2048.
   These are commanded codes, not calibrated noise amplitude measurements. */
static inline uint16_t grain_code(uint32_t pixel,unsigned level)
{
 static const int32_t peak[4]={0,384,896,1536};
 if(level==0u||level>3u)return 2048u;
 uint32_t x=(pixel+1u)*0x9e3779b9u^0xa341316cu;
 if(!x)x=1u;
 int32_t sum=0;
 for(unsigned i=0;i<12u;++i){x^=x<<13u;x^=x>>17u;x^=x<<5u;sum+=(int32_t)(x>>24u);}
 return (uint16_t)(2048+(sum-1530)*peak[level]/1530);
}
#endif
