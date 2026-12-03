#include "act_core.h"
#define REFERENCE_WORD UINT32_C(0x08000001)
static uint16_t u16(const uint8_t*p){return (uint16_t)p[0]|((uint16_t)p[1]<<8);}
static uint32_t u32(const uint8_t*p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static void put16(uint8_t*p,uint16_t x){p[0]=(uint8_t)x;p[1]=(uint8_t)(x>>8);}
static void put32(uint8_t*p,uint32_t x){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(i*8));}
void act_init(act_controller*c,act_io io){
 if(!c)return;
 c->io=io;c->state=ACT_DISABLED;c->entered_us=0;c->rails_valid=false;c->stages_authorized=false;c->fault_code=0;
 if(io.run)io.run(io.user,false);
 if(io.stop_acquisition)io.stop_acquisition(io.user);
 if(io.idle_spi)io.idle_spi(io.user);
}
void act_authorize_staged_connection(act_controller*c,bool s1,bool s2){
 if(!c)return;
 if(c->state==ACT_FAULT){c->stages_authorized=false;return;}
 c->stages_authorized=s1&&s2;
 if(!c->stages_authorized && c->state!=ACT_DISABLED && c->state!=ACT_FAULT)act_fault(c,4);
}
void act_fault(act_controller*c,uint32_t reason){
 if(!c)return;
 /* Publish the fault before callbacks: interrupted transitions cannot revive it. */
 c->state=ACT_FAULT;c->fault_code=reason;c->rails_valid=false;
 if(reason)c->stages_authorized=false;
 /* Inhibit both analog and DAC paths before stopping engines or changing pin idle. */
 if(c->io.run)c->io.run(c->io.user,false);
 if(c->io.stop_acquisition)c->io.stop_acquisition(c->io.user);
 if(c->io.idle_spi)c->io.idle_spi(c->io.user);
 /* There is intentionally no fault-time SPI DAC power-down write. */
}
void act_disable(act_controller*c){
 if(!c)return;
 act_state expected=c->state;
 while(expected!=ACT_FAULT &&
       !atomic_compare_exchange_weak(&c->state,&expected,ACT_DISABLED)){}
 if(c->io.run)c->io.run(c->io.user,false);
 if(c->io.stop_acquisition)c->io.stop_acquisition(c->io.user);
 if(c->io.idle_spi)c->io.idle_spi(c->io.user);
 c->rails_valid=false;
}
bool act_request_enable(act_controller*c,uint32_t now){
 if(!c||c->state!=ACT_DISABLED||!c->stages_authorized||!c->rails_valid||!c->io.run||!c->io.write_word)return false;
 act_state expected=ACT_DISABLED;
 if(!atomic_compare_exchange_strong(&c->state,&expected,ACT_ENABLE_GUARD))return false;
 c->io.run(c->io.user,true);
 c->entered_us=c->io.now_us?c->io.now_us(c->io.user):now;
 return c->state==ACT_ENABLE_GUARD&&c->stages_authorized&&c->rails_valid;
}
void act_tick(act_controller*c,uint32_t now,bool valid){
 if(!c)return;
 if(c->state==ACT_FAULT){c->rails_valid=false;return;}
 c->rails_valid=valid;
 if(!valid){if(c->state!=ACT_DISABLED&&c->state!=ACT_FAULT)act_fault(c,1);return;}
 uint32_t elapsed=now-c->entered_us;
 if(c->state==ACT_ENABLE_GUARD&&elapsed>=100){
  if(!c->io.write_word(c->io.user,REFERENCE_WORD)){
   /* A bounded interrupt-time STOP may cancel a word. Do not convert that
      completed state cancellation into an unrelated transport fault. */
   if(c->state!=ACT_DISABLED&&c->state!=ACT_FAULT)act_fault(c,2);
   return;
  }
  /* The project dwell starts at command completion, not before SPI service. */
  c->entered_us=c->io.now_us?c->io.now_us(c->io.user):now;
  act_state expected=ACT_ENABLE_GUARD;
  (void)atomic_compare_exchange_strong(&c->state,&expected,ACT_REFERENCE_DWELL);
 }else if(c->state==ACT_REFERENCE_DWELL&&elapsed>=5000){
  act_state expected=ACT_REFERENCE_DWELL;
  (void)atomic_compare_exchange_strong(&c->state,&expected,ACT_READY);
 }
}
uint16_t act_rgb_to_dac(uint8_t x){
 /* 12-bit -1 option, nominal 2.5-V span: 0.25 to 2.25 V, nearest code. */
 return (uint16_t)((UINT32_C(4096)*(255u+8u*x)+1275u)/(2550u));
}
uint8_t act_adc_to_rgb(uint16_t sample){
 /* Split-shunt nominal-only: 1996 ohm series, 500||2500 ohm shunt, 3.3 V
    reference, zero switch resistance, ideal 0.25/2.25 V RGB endpoints.
    Rounded 16-bit codes are 857/7717; this is not measured calibration. */
 const act_adc_calibration nominal={0u,{857u,857u,857u},{7717u,7717u,7717u},ACT_ADC_TOPOLOGY_BYTES};
 return act_adc_to_rgb_calibrated(&nominal,0u,sample);
}
static act_adc_calibration adc_calibration={0u,{857u,857u,857u},{7717u,7717u,7717u},ACT_ADC_TOPOLOGY_BYTES};
static bool calibration_bounds(const act_adc_calibration *c){
 if(!c)return false;
 const uint8_t topology[ACT_ADC_TOPOLOGY_ID_BYTES]=ACT_ADC_TOPOLOGY_BYTES;
 for(unsigned i=0;i<ACT_ADC_TOPOLOGY_ID_BYTES;++i)
  if(c->topology[i]!=topology[i])return false;
 for(unsigned i=0;i<3u;++i)if(c->white[i]<=c->black[i])return false;
 return true;
}
bool act_adc_set_calibration(const act_adc_calibration *c){
 if(!calibration_bounds(c)||!c->version)return false;
 if(c->version==adc_calibration.version)
  for(unsigned i=0;i<3u;++i)
   if(c->black[i]!=adc_calibration.black[i]||c->white[i]!=adc_calibration.white[i])return false;
 adc_calibration=*c;return true;
}
void act_adc_get_calibration(act_adc_calibration *c){if(c)*c=adc_calibration;}
uint8_t act_adc_to_rgb_calibrated(const act_adc_calibration *c,unsigned channel,uint16_t sample){
 if(channel>=3u||!calibration_bounds(c))return 0u;
 uint32_t black=c->black[channel],white=c->white[channel],span=white-black;
 if(sample<=black)return 0;
 if(sample>=white)return 255;
 return (uint8_t)(((uint32_t)(sample-black)*255u+span/2u)/span);
}
static uint32_t record_crc(const uint8_t *p,unsigned count){
 uint32_t crc=UINT32_MAX;
 for(unsigned i=0;i<count;++i){
  crc^=p[i];
  for(unsigned b=0;b<8u;++b)crc=(crc>>1)^((crc&1u)?UINT32_C(0xedb88320):0u);
 }
 return ~crc;
}
bool act_adc_encode_calibration(const act_adc_calibration *c,uint8_t p[ACT_CALIBRATION_RECORD_BYTES]){
 if(!p||!calibration_bounds(c))return false;
 const uint8_t magic[8]={'A','C','T','C','A','L','2',0};
 for(unsigned i=0;i<8u;++i)p[i]=magic[i];
 put32(p+8,c->version);put32(p+12,c->version?1u:0u);
 for(unsigned i=0;i<3u;++i){put16(p+16u+2u*i,c->black[i]);put16(p+22u+2u*i,c->white[i]);}
 for(unsigned i=0;i<ACT_ADC_TOPOLOGY_ID_BYTES;++i)p[28u+i]=c->topology[i];
 put32(p+60,record_crc(p,60u));return true;
}
bool act_adc_decode_calibration(const uint8_t p[ACT_CALIBRATION_RECORD_BYTES],act_adc_calibration *c){
 if(!p||!c)return false;
 const uint8_t magic[8]={'A','C','T','C','A','L','2',0};
 for(unsigned i=0;i<8u;++i)if(p[i]!=magic[i])return false;
 act_adc_calibration decoded={0};decoded.version=u32(p+8);
 if(u32(p+12)!=(decoded.version?1u:0u)||u32(p+60)!=record_crc(p,60u))return false;
 for(unsigned i=0;i<3u;++i){decoded.black[i]=u16(p+16u+2u*i);decoded.white[i]=u16(p+22u+2u*i);}
 for(unsigned i=0;i<ACT_ADC_TOPOLOGY_ID_BYTES;++i)decoded.topology[i]=p[28u+i];
 if(!calibration_bounds(&decoded))return false;
 *c=decoded;return true;
}
bool act_aux_bounds(int32_t bias,uint32_t noise){
 /* Range-check before negation/addition, including INT32_MIN/UINT32_MAX. */
 if(bias<-(int32_t)ACT_AUX_BUDGET||bias>(int32_t)ACT_AUX_BUDGET||noise>ACT_AUX_BUDGET)
  return false;
 uint32_t magnitude=(uint32_t)(bias<0?-bias:bias);
 return noise<=ACT_AUX_BUDGET-magnitude;
}
static bool capture_bounds(const act_capture_identity *c,bool legacy){
 if(!c||!c->width||c->width>320u||!c->height||c->height>240u||
    !c->noise_seed||!calibration_bounds(&c->calibration))return false;
 if(legacy)return (c->path==ACT_CAPTURE_DIRECT||c->path==ACT_CAPTURE_EFFECTS)&&
  c->brightness_code==ACT_DAC_MIDPOINT&&c->noise_amplitude<=1638u&&
  (c->path!=ACT_CAPTURE_DIRECT||!c->noise_amplitude);
 if(c->brightness_code>4095u||
    !act_aux_bounds((int32_t)c->brightness_code-(int32_t)ACT_DAC_MIDPOINT,c->noise_amplitude))return false;
 if(c->path==ACT_CAPTURE_EFFECTS)return true;
 return (c->path==ACT_CAPTURE_DIRECT||c->path==ACT_CAPTURE_NEUTRAL)&&
  c->brightness_code==ACT_DAC_MIDPOINT&&!c->noise_amplitude;
}
bool act_capture_encode(const act_capture_identity *c,uint8_t p[ACT_CAPTURE_RECORD_BYTES]){
 uint8_t cal[ACT_CALIBRATION_RECORD_BYTES];
 if(!p||!capture_bounds(c,false)||!act_adc_encode_calibration(&c->calibration,cal))return false;
 const uint8_t magic[8]={'A','C','T','C','A','P','3',0};
 for(unsigned i=0;i<8u;++i)p[i]=magic[i];
 put32(p+8,3u);put32(p+12,c->sequence);put32(p+16,c->width);put32(p+20,c->height);
 put32(p+24,c->path);put32(p+28,c->noise_amplitude);put32(p+32,c->noise_seed);
 put32(p+36,u32(cal+60));put32(p+40,c->brightness_code);
 for(unsigned i=0;i<ACT_ADC_TOPOLOGY_ID_BYTES;++i)p[44u+i]=c->calibration.topology[i];
 put32(p+76,record_crc(p,76u));return true;
}
bool act_capture_decode(const uint8_t p[ACT_CAPTURE_RECORD_BYTES],
 const uint8_t cal[ACT_CALIBRATION_RECORD_BYTES],act_capture_identity *c){
 if(!p||!cal||!c)return false;
 const uint8_t magic[6]={'A','C','T','C','A','P'};
 for(unsigned i=0;i<6u;++i)if(p[i]!=magic[i])return false;
 bool legacy=p[6]=='2'&&u32(p+8)==2u;
 if(p[7]||(!legacy&&(p[6]!='3'||u32(p+8)!=3u))||
    (legacy&&u32(p+40)!=0u)||u32(p+76)!=record_crc(p,76u)||u32(p+36)!=u32(cal+60))return false;
 for(unsigned i=0;i<ACT_ADC_TOPOLOGY_ID_BYTES;++i)if(p[44u+i]!=cal[28u+i])return false;
 act_capture_identity decoded={0};
 decoded.sequence=u32(p+12);decoded.width=u32(p+16);decoded.height=u32(p+20);
 decoded.path=u32(p+24);decoded.noise_amplitude=u32(p+28);decoded.noise_seed=u32(p+32);
 decoded.brightness_code=legacy?ACT_DAC_MIDPOINT:u32(p+40);
 if(!act_adc_decode_calibration(cal,&decoded.calibration)||!capture_bounds(&decoded,legacy))return false;
 *c=decoded;return true;
}
uint32_t act_dac_word(uint8_t cmd,uint8_t ch,uint16_t code){return ((uint32_t)(cmd&15u)<<24)|((uint32_t)(ch&15u)<<20)|((uint32_t)(code&4095u)<<8);}
bool act_write_rgb(act_controller*c,uint8_t r,uint8_t g,uint8_t b,bool noise,uint16_t n){
 if(!c||c->state!=ACT_READY||!c->rails_valid)return false;
 uint32_t words[4];unsigned count=0;
 if(noise)words[count++]=act_dac_word(0,4,n>4095?4095:n);
 words[count++]=act_dac_word(0,0,act_rgb_to_dac(r));
 words[count++]=act_dac_word(0,1,act_rgb_to_dac(g));
 /* Write B's input and update all outputs on this one transaction. */
 words[count++]=act_dac_word(2,2,act_rgb_to_dac(b));
 for(unsigned i=0;i<count;i++){
  if(c->state!=ACT_READY||!c->rails_valid)return false;
  if(!c->io.write_word(c->io.user,words[i])){
   if(c->state!=ACT_DISABLED&&c->state!=ACT_FAULT)act_fault(c,3);
   return false;
  }
 }
 return c->state==ACT_READY&&c->rails_valid;
}
uint16_t act_rgb565(uint8_t r,uint8_t g,uint8_t b){return (uint16_t)(((uint16_t)(r>>3)<<11)|((uint16_t)(g>>2)<<5)|(b>>3));}
bool act_bmp_open(act_bmp*out,const uint8_t*d,size_t n){
 if(!out||!d||n<54||d[0]!='B'||d[1]!='M'||u32(d+14)!=40||u16(d+26)!=1||u16(d+28)!=24||u32(d+30)!=0)return false;
 uint32_t w=u32(d+18),rawh=u32(d+22),off=u32(d+10),size=u32(d+2);
 if(w==0||w>320||rawh==0||rawh==UINT32_C(0x80000000)||off<54||off>n||size<off||size>n)return false;
 bool top=(rawh&UINT32_C(0x80000000))!=0;uint32_t h=top?(~rawh+1u):rawh;
 if(h>240)return false;
 uint32_t stride=(w*3u+3u)&~3u;uint64_t end=(uint64_t)off+(uint64_t)stride*h;
 if(end>size||end>n)return false;
 *out=(act_bmp){d,n,w,h,stride,off,top};return true;
}
bool act_bmp_pixel(const act_bmp*b,uint32_t x,uint32_t y,uint8_t rgb[3]){
 if(!b||!b->data||!rgb||x>=b->width||y>=b->height)return false;
 uint32_t row=b->top_down?y:b->height-1u-y;size_t i=b->offset+(size_t)row*b->stride+(size_t)x*3u;
 if(i>b->length||b->length-i<3)return false;
 rgb[0]=b->data[i+2];rgb[1]=b->data[i+1];rgb[2]=b->data[i];return true;
}
bool act_bmp_write(uint8_t*d,size_t cap,const uint8_t*rgb,uint32_t w,uint32_t h,size_t*written){
 if(!d||!rgb||!written||!w||w>320||!h||h>240)return false;
 uint32_t stride=(w*3u+3u)&~3u;size_t size=54u+(size_t)stride*h;if(cap<size)return false;
 for(size_t i=0;i<size;i++)d[i]=0;
 d[0]='B';d[1]='M';put32(d+2,(uint32_t)size);put32(d+10,54);put32(d+14,40);put32(d+18,w);put32(d+22,h);put16(d+26,1);put16(d+28,24);put32(d+34,stride*h);
 for(uint32_t y=0;y<h;y++)for(uint32_t x=0;x<w;x++){
  size_t src=((size_t)y*w+x)*3,dst=54u+(size_t)(h-1-y)*stride+x*3u;
  d[dst]=rgb[src+2];d[dst+1]=rgb[src+1];d[dst+2]=rgb[src];
 }
 *written=size;return true;
}
