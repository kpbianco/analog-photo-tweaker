#include "analog.h"
#include "effects_pins.h"
#include "app.h"
#include "text.h"
void *memset(void *,int,size_t);
static struct {
 unsigned armed,fixture,noise; /* 1=adapter, 2=Effects, 3=passive, 4=output probe; permission expires before use. */
 uint32_t armed_at,started,phase_at,vref,quiet;
 uint16_t brightness;
 unsigned phase,sample,phases,hold_mask;
 uint32_t hold_ms;
 bool probe,reference,active,initializing,external,bypass,valid,passive,sweep,hold,hold_filled;
 const char *last;
 uint16_t ref[ANALOG_COUNT];
 uint16_t data[ANALOG_SWEEP_PHASES][ANALOG_COUNT][3];
} s;
static struct {bool valid;uint32_t vref,black[3],span[3];char id[17];} cal;
static const unsigned sweep_masks[ANALOG_SWEEP_PHASES]={0u,1u,2u,4u,3u,5u,6u,7u,0u,1u,2u,4u,0u};
static unsigned phase_mask(unsigned phase)
{
 if(s.passive)return 0u;
 if(s.hold)return s.hold_mask;
 if(s.sweep)return phase<ANALOG_SWEEP_PHASES?sweep_masks[phase]:0u;
 return phase>=1u&&phase<=3u?1u<<(phase-1u):0u;
}
void analog_init(void){memset(&s,0,sizeof(s));memset(&cal,0,sizeof(cal));s.brightness=2048u;s.last="boot";s.quiet=ANALOG_MIN_QUIET_TICKS;}
const char *analog_render_path(void){return cal.valid?ANALOG_PATH_RELATIVE:ANALOG_PATH_NOMINAL;}
bool analog_busy(void){return s.active||s.initializing||s.external;}
bool analog_run(void){return analog_hw_run();}
void analog_stop(void)
{
 analog_hw_stop();s.armed=0u;
 if(s.active||s.external){s.last="stopped";s.valid=false;}
 s.active=s.external=false;
}
static void fail(const char *why){analog_stop();s.last=why;}
void analog_tick(uint32_t now)
{
 if(s.armed&&(uint32_t)(now-s.armed_at)>5000u){s.armed=0;s.last="arm_expired";}
 if(!s.active)return;
 if((uint32_t)(now-s.started)>(s.hold?s.hold_ms+1000u:3000u)){fail("timeout");return;}
 if(s.phase==0u&&s.sample==0u&&!s.initializing){
  s.initializing=true;bool ok=s.probe?analog_hw_output_probe_start(s.hold_mask):s.reference?analog_hw_reference_start():analog_hw_adc_start();s.initializing=false;
  if(!s.active){analog_hw_stop();return;}
  if(!ok){fail(s.probe?"probe_init_failed":"adc_init_failed");return;}
  if(s.hold&&!s.probe)analog_hw_pull_mask(s.hold_mask);
  s.phase_at=now;s.sample=1u;return; /* settling sentinel, no data yet */
 }
 if(s.probe){
  if(analog_hw_fault()){fail("probe_fault");return;}
  if((uint32_t)(now-s.started)>=s.hold_ms){analog_hw_stop();s.active=false;s.last="output_hold_complete";}
  return; /* meter-only mode: never acquire or export ADC samples */
 }
 if(s.hold&&(uint32_t)(now-s.started)>=s.hold_ms){analog_hw_stop();s.active=false;s.phase=1u;s.valid=s.hold_filled;s.last=s.valid?"hold_ready":"hold_incomplete";return;}
 if((uint32_t)(now-s.phase_at)<10u)return;
 unsigned index=s.sample-1u;
 bool ok=analog_hw_adc_read(s.data[s.phase][index]);
 if(ok&&s.active&&s.reference)ok=analog_hw_reference_read(&s.ref[index]);
 /* A serial STOP can run inside the driver's cooperative wait. Preserve its
    cancellation result instead of relabeling it as an acquisition fault. */
 if(!s.active)return;
 if(!ok){fail("adc_read_failed");return;}
 ++s.sample;
 if(s.sample<=ANALOG_COUNT)return;
 if(s.hold){s.sample=1u;s.hold_filled=true;return;}
 ++s.phase;s.sample=1u;s.phase_at=now;
 if(s.phase==s.phases){analog_hw_stop();s.active=false;s.valid=true;s.last=s.reference?"reference_ready":s.passive?"baseline_ready":s.sweep?"sweep_ready":"screen_ready";}
 else if(!s.passive)analog_hw_pull_mask(phase_mask(s.phase));
}
bool analog_command(char **v,size_t n,char *reply,size_t cap,bool occupied)
{
 if(!n)return false;
 bool command=eq(v[0],"ANALOG_RASTER_TIMING")||eq(v[0],"ANALOG_TIMING")||eq(v[0],"ADAPTER_OUTPUT_HOLD")||eq(v[0],"ADC3_REFERENCE")||eq(v[0],"ANALOG_ARM")||eq(v[0],"ADAPTER_TEST")||eq(v[0],"ADAPTER_BASELINE")||eq(v[0],"ADAPTER_SWEEP")||eq(v[0],"ADAPTER_HOLD")||eq(v[0],"EFFECTS_PREFLIGHT")||eq(v[0],"ANALOG_STATUS")||eq(v[0],"ANALOG_RAW")||eq(v[0],"ANALOG_CAL")||eq(v[0],"ANALOG_CAL_LOAD")||eq(v[0],"ANALOG_CAL_CLEAR")||eq(v[0],"ANALOG_CAL_INFO");
 if(!command)return false;
 text_buf b={reply,0,cap};add(&b,"ERR analog");
 if(n==1u&&eq(v[0],"ANALOG_RASTER_TIMING")){
  analog_timing t;analog_hw_timing(&t);b.n=0;add(&b,"OK raster_timing scope=software_latch_intervals_not_scope");
  field(&b," rows=",t.rows);field(&b," within_count=",t.within_count);field(&b," within_min=",t.within_min);field(&b," within_max=",t.within_max);field(&b," within_sum=",t.within_sum);field(&b," near100=",t.near100);field(&b," near150=",t.near150);add(&b," row_prime_ticks=1000");return true;
 }
 if(n==1u&&eq(v[0],"ANALOG_TIMING")){
  analog_timing t;analog_hw_timing(&t);b.n=0;add(&b,"OK timing scope=software_read_completion_not_aperture");
  field(&b," pixels=",t.pixels);field(&b," r_min=",t.read_min[0]);field(&b," r_max=",t.read_max[0]);
  field(&b," g_min=",t.read_min[1]);field(&b," g_max=",t.read_max[1]);field(&b," b_min=",t.read_min[2]);field(&b," b_max=",t.read_max[2]);
  field(&b," period_min=",t.period_min);field(&b," period_max=",t.period_max);add(&b," tick_hz_nominal=1000000");return true;
 }
 if(n==1u&&eq(v[0],"ANALOG_STATUS")){
  b.n=0;add(&b,"OK analog topology=" ANALOG_TOPOLOGY " topology_sha=" ANALOG_TOPOLOGY_SHA256 " calibration=");add(&b,cal.valid?"relative_bypass_v1":"none");add(&b," wiring=" EFFECTS_WIRING_ID);
  add(&b," fixture=");add(&b,s.fixture==1u?"adapter_fixture":s.fixture==2u?"effects_fixture":s.fixture==3u?"adapter_passive":s.fixture==4u?"adapter_output_probe":"none");
  add(&b," last=");add(&b,s.last);field(&b," armed=",s.armed);field(&b," active=",analog_busy()?1u:0u);
  field(&b," valid=",s.valid?1u:0u);field(&b," phase=",s.phase);field(&b," samples=",s.probe?0u:ANALOG_COUNT);
  field(&b," phases=",s.phases);
  field(&b," vref_mv=",s.vref);field(&b," quiet_ticks=",s.quiet);field(&b," bypass=",s.bypass?1u:0u);field(&b," dac_noise=",s.noise);
  field(&b," hw_fault=",analog_hw_fault());
  if(s.reference){field(&b," vrefint_cal=",analog_hw_reference_cal());add(&b," reference_adc=ADC3_19_raw16 reference_acq=810.5");}
  if(s.probe){add(&b," stimulus=weak_pull_PF4_PF5_PF6 adc=off");field(&b," mask=",s.hold_mask);field(&b," duration_ms=",s.hold_ms);}
  else add(&b," adc=ADC3_9_4_8_raw16 acq=64.5");
  field(&b," cache_flags=",analog_hw_cache_flags());field(&b," spi_hz_nominal=",ANALOG_SPI_HZ);field(&b," period_ticks=",ANALOG_PERIOD_TICKS);
  add(&b," tick_hz_nominal=1000000");field(&b," min_quiet_ticks=",ANALOG_MIN_QUIET_TICKS);return true;
 }
 if(n==1u&&eq(v[0],"ANALOG_CAL_INFO")){
  b.n=0;add(&b,"OK calibration id=");add(&b,cal.valid?cal.id:"none");field(&b," vref_mv=",cal.valid?cal.vref:0u);
  field(&b," r_black=",cal.black[0]);field(&b," r_span=",cal.span[0]);field(&b," g_black=",cal.black[1]);field(&b," g_span=",cal.span[1]);field(&b," b_black=",cal.black[2]);field(&b," b_span=",cal.span[2]);
  add(&b," absolute=0 storage=volatile");return true;
 }
 if(occupied||analog_busy()){b.n=0;add(&b,"ERR busy");return true;}
 if(n==1u&&eq(v[0],"ANALOG_CAL_CLEAR")){memset(&cal,0,sizeof(cal));s.armed=0u;b.n=0;add(&b,"OK calibration_cleared");return true;}
 if(n==11u&&eq(v[0],"ANALOG_CAL_LOAD")&&!s.armed){
  uint32_t mv,black[3],span[3];bool ok=analog_hw_uid_matches(v[1])&&eq(v[2],ANALOG_TOPOLOGY_SHA256)&&u32(v[3],&mv)&&mv>=3000u&&mv<=3600u;
  size_t len=0;while(v[4][len]){if(len>=16u||unhex(v[4][len])<0){ok=false;break;}++len;}if(len!=16u)ok=false;
  for(unsigned c=0;c<3u;++c)if(!u32(v[5u+2u*c],&black[c])||!u32(v[6u+2u*c],&span[c])||black[c]>8192u||span[c]<2048u||span[c]>60000u||black[c]+span[c]>65535u)ok=false;
  if(ok){cal.vref=mv;for(unsigned c=0;c<3u;++c){cal.black[c]=black[c];cal.span[c]=span[c];}for(unsigned i=0;i<16u;++i)cal.id[i]=v[4][i];cal.id[16]=0;cal.valid=true;b.n=0;add(&b,"OK calibration_loaded id=");add(&b,cal.id);}
  return true;
 }
 if(n==1u&&eq(v[0],"EFFECTS_PREFLIGHT")){
  unsigned pins=analog_hw_signals();b.n=0;add(&b,"OK preflight ready=");num(&b,pins&1u);
  field(&b," pin_levels=",pins);add(&b," enabled=0 scope=gpio_only physical_checks=required");return true;
 }
 if((n==6u||n==7u)&&eq(v[0],"ANALOG_ARM")){
  uint32_t mv,quiet,by,noise=0u;unsigned kind=eq(v[1],"adapter")?1u:eq(v[1],"effects")?2u:eq(v[1],"passive")?3u:eq(v[1],"output_probe")?4u:0u;
  if((n==6u||(u32(v[6],&noise)&&noise<=3u&&kind==2u))&&kind&&u32(v[2],&mv)&&mv>=3000u&&mv<=3600u&&u32(v[3],&by)&&by<=1u&&u32(v[4],&quiet)&&quiet>=(kind==2u?ANALOG_MIN_QUIET_TICKS:27u)&&quiet<=5000u&&eq(v[5],kind==2u?"IDC_VERIFIED":"VERIFIED")){
   if(kind==2u&&cal.valid&&mv!=cal.vref){b.n=0;add(&b,"ERR calibration_reference");return true;}
   s.armed=s.fixture=kind;s.vref=mv;s.bypass=by!=0u;s.noise=s.bypass?0u:noise;s.quiet=quiet;s.armed_at=platform_ms();s.last="armed";
   b.n=0;add(&b,"OK armed permission=operator_only lease_ms=5000");
  }return true;
 }
 if(n==1u&&(((eq(v[0],"ADAPTER_TEST")||eq(v[0],"ADAPTER_SWEEP"))&&s.armed==1u)||((eq(v[0],"ADAPTER_BASELINE")||eq(v[0],"ADC3_REFERENCE"))&&s.armed==3u))&&(uint32_t)(platform_ms()-s.armed_at)<=5000u){
  s.probe=false;s.reference=eq(v[0],"ADC3_REFERENCE");s.hold=false;s.passive=s.armed==3u;s.sweep=eq(v[0],"ADAPTER_SWEEP");s.phases=s.passive?1u:s.sweep?ANALOG_SWEEP_PHASES:ANALOG_PHASES;
  s.armed=0;s.valid=false;s.phase=s.sample=0u;s.active=true;s.started=platform_ms();s.last="running";
  b.n=0;add(&b,s.reference?"OK reference stimulus=none":s.passive?"OK baseline stimulus=none":s.sweep?"OK sweep stimulus=input_weak_pullups_PE2_PE3_PE4":"OK screen stimulus=input_weak_pullups_PE2_PE3_PE4");return true;
 }
 if(n==3u&&((eq(v[0],"ADAPTER_HOLD")&&s.armed==1u)||(eq(v[0],"ADAPTER_OUTPUT_HOLD")&&s.armed==4u))&&(uint32_t)(platform_ms()-s.armed_at)<=5000u){
  uint32_t mask,ms;if(u32(v[1],&mask)&&mask<=7u&&(mask!=0u||s.armed==1u)&&u32(v[2],&ms)&&ms>=100u&&ms<=10000u){
   s.probe=s.armed==4u;s.reference=false;s.hold=true;s.hold_filled=false;s.hold_mask=mask;s.hold_ms=ms;s.passive=s.sweep=false;s.phases=s.probe?0u:1u;
   s.armed=0u;s.valid=false;s.phase=s.sample=0u;s.active=true;s.started=platform_ms();s.last="holding";
   b.n=0;add(&b,s.probe?"OK output_hold stimulus=input_weak_pullups_PF4_PF5_PF6 adc=off":"OK hold stimulus=input_weak_pullups_PE2_PE3_PE4");field(&b," mask=",mask);field(&b," duration_ms=",ms);
  }return true;
 }
 if(n==3u&&eq(v[0],"ANALOG_RAW")&&s.valid){
  uint32_t phase,index;if(u32(v[1],&phase)&&phase<s.phases&&u32(v[2],&index)&&index<ANALOG_COUNT){
   b.n=0;add(&b,"OK sample");field(&b," phase=",phase);field(&b," index=",index);
   field(&b," r=",s.data[phase][index][0]);field(&b," g=",s.data[phase][index][1]);field(&b," b=",s.data[phase][index][2]);
   field(&b," mask=",phase_mask(phase));
   if(s.reference)field(&b," vrefint=",s.ref[index]);
  }return true;
 }
 /* Old calibration format remains rejected; only explicit versioned load exists. */
 if(eq(v[0],"ANALOG_CAL")){b.n=0;add(&b,"ERR calibration_unsupported topology=" ANALOG_TOPOLOGY);}
 return true;
}
static uint32_t nominal_black,nominal_span;
bool analog_set_brightness(uint16_t code)
{
 if(code>4095u||analog_busy())return false;
 s.brightness=code;return true;
}
bool analog_external_begin(void)
{
 if(s.armed!=2u||(uint32_t)(platform_ms()-s.armed_at)>5000u)return false;
 s.probe=s.reference=false;s.armed=0;s.valid=false;s.external=true;s.last="external_running";s.initializing=true;
 bool ok=analog_hw_external_adc_start();
 if(ok&&s.external)ok=analog_hw_effects_start(s.bypass,s.brightness);
 if(ok&&s.external)ok=analog_hw_noise(s.noise);
 s.initializing=false;
 if(!ok||!s.external){fail("effects_init_failed");return false;}
 nominal_black=(uint32_t)(UINT64_C(65535)*250u*ANALOG_GAIN_PPM/(s.vref*UINT64_C(1000000)));
 nominal_span=(uint32_t)(UINT64_C(65535)*2000u*ANALOG_GAIN_PPM/(s.vref*UINT64_C(1000000)));
 return true;
}
bool analog_external_row_begin(const uint8_t rgb[3])
{
 if(!s.external||!analog_hw_row_begin(rgb)){fail("row_init_failed");return false;}return true;
}
bool analog_external_pixel(const uint8_t rgb[3],uint16_t raw[3],uint8_t out[3])
{
 if(!s.external||!analog_hw_effects_pixel(rgb,raw,s.quiet)){fail("effects_sample_failed");return false;}
 /* Nominal Effects-only gain. 0.25..2.25 V input; measured VREF is operator data.
    uint64 avoids overflow; this is never represented as calibrated RGB. */
 uint32_t black=nominal_black,span=nominal_span;
 for(unsigned c=0;c<3u;++c){
  int32_t value=((int32_t)raw[c]-(int32_t)(cal.valid?cal.black[c]:black))*255/(int32_t)(cal.valid?cal.span[c]:span);
  out[c]=(uint8_t)(value<0?0:value>255?255:value);
 }
 return true;
}
void analog_external_end(void){analog_hw_stop();s.external=false;s.last="external_complete";}
