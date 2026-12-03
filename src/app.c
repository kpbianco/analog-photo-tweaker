#include "app.h"
#include "analog.h"
#include "brightness.h"
#include "text.h"
#include "act_effects.h"
#include "act_target.h"
#include "demo_assets.h"
#include <stdbool.h>
bool act_lcd_test_bars(void);
void *memset(void *destination,int value,size_t length);
void *memcpy(void *destination,const void *source,size_t length);
size_t strlen(const char *text);

#ifdef APP_HOST_TEST
#define FRAME
#define RAW
#else
#define FRAME __attribute__((section(".framebuffer"),aligned(32)))
#define RAW __attribute__((section(".dma_buffer"),aligned(32)))
#endif
static uint8_t source[APP_BYTES] FRAME, result_rgb[APP_BYTES] FRAME;
static uint16_t raw_samples[APP_RAW_SAMPLES] RAW;
/* Independent original-derived stimulus, max160x120; no preview enlargement. */
static uint8_t final_source[APP_RAW_SAMPLES] RAW;
static struct {
 bool source_valid,requested,capturing,saving,hold_after;
 uint32_t width,height,source_crc,state,frame,raw_crc,out_crc,capture_ms,shown_until;
 uint32_t renders,saves,notice_until;
 const char *reason;
 char filename[13];
} f;
static bool final_request(bool hold);
static void final_tick(void);
/* Full-resolution retained display and original; final_source is the shared
   immutable original-derived drive cache for live and explicit final captures. */
static uint8_t demo_good[APP_RAW_SAMPLES] RAW, demo_original[APP_RAW_SAMPLES] FRAME;
static struct {
 bool enabled,assets,load_pending,awaiting_capture,saving,fallback,any,held_rows;
 bool ready_seen,card_known,card_present,good_analog,recover_pending;
 uint32_t width,height,bytes;
 uint32_t next_scan,next_card,next_ui,ready_since,source_crc,good_crc,good_frame;
 uint32_t successes,blank_frames,failures,card_insertions,dark_frames;
 uint32_t recoveries,recovery_stage,recovery_due,next_recovery,direct_mask,effects_mask;
 uint32_t probe_low[2][3],probe_high[2][3];
 const char *recovery_status;
 const char *reason,*source_origin;
} d;
static struct {
 bool bypass,active_bypass,good_bypass,selecting,dirty;
 unsigned noise,active_noise,good_noise,draft;
 unsigned brightness,active_brightness,good_brightness;
} control;
static const char *noise_name(unsigned n){return n==1u?"LOW":n==2u?"MED":n==3u?"HIGH":"OFF";}
static bool control_snapshot(void)
{
 control.active_bypass=control.bypass;control.active_noise=control.bypass?0u:control.noise;
 control.active_brightness=control.brightness;
 return analog_set_brightness(brightness_code(control.active_brightness));
}
static void demo_tick(uint32_t now);
static bool demo_visible(const uint8_t *pixels);
typedef enum {IDLE,UPLOAD,PROCESS,LOOP,EXTERNAL,LCD_INIT,LCD_SOURCE,LCD_RESULT,LCD_BARS,
              SD_MOUNT,SD_LIST,SD_LOAD,SD_SAVE,SD_EJECT,SD_SAVE_NEXT,SD_PROBE} job_kind;
static struct {
 job_kind job;
 bool source_valid,result_valid,raw_valid,cancel,ui,lcd,sd,auto_show,io_inflight;
 bool button_monitor,button_save,save_requested,scan_display,scan_drawing;
 bool media_known,media_available;
 uint32_t save_state,save_frame,save_crc,save_scale,save_width,save_height,save_button_count,note_until;
 char saved_name[13];
 uint32_t scan_rows;
 uint32_t scale;
 uint32_t button_count;
 uint32_t width,height,bytes,received,position,generation,frame,src_crc,out_crc,raw_crc;
 uint32_t started,last_activity,elapsed;
 uint32_t out_acc,raw_acc;
 const char *last,*path,*save_origin;
 char filename[13];
 char names[ACT_IMAGE_LIST_CAPACITY][ACT_IMAGE_NAME_BYTES];
 unsigned names_count;
 bool names_truncated;
 act_effect_processor effects;
} a;

static uint32_t crc_update(uint32_t crc,uint8_t value)
{crc^=value;for(unsigned b=0;b<8u;++b)crc=(crc>>1)^((crc&1u)?0xedb88320u:0u);return crc;}
uint32_t app_crc(const uint8_t *p,size_t n)
{
 uint32_t crc=UINT32_MAX;
 while(n--){crc=crc_update(crc,*p++);if((n&31u)==0u&&(a.job==SD_LOAD||(d.enabled&&a.io_inflight)))platform_poll();}
 return ~crc;
}
static bool busy(void){return a.job!=IDLE||a.io_inflight||analog_busy();}
bool app_is_busy(void){return busy();}
void app_ui_lost(void){a.ui=a.lcd=a.sd=false;}
bool app_cancelled(void){if(a.scan_drawing&&(!analog_run()||analog_hw_fault()))a.cancel=true;if((a.job!=IDLE&&a.job!=UPLOAD)||(d.enabled&&a.io_inflight)){if((uint32_t)(platform_ms()-a.started)>30000u)a.cancel=true;}return a.cancel;}
bool app_ui_allowed(void){return a.ui;}
bool act_storage_service(void){platform_poll();return !app_cancelled();}
static void invalidate_result(void){a.result_valid=false;a.raw_valid=false;a.out_crc=0;a.raw_crc=0;}
static void complete_source(void)
{
 bool loading=a.job==SD_LOAD||(d.enabled&&a.io_inflight);
 a.bytes=a.width*a.height*3u;a.src_crc=app_crc(source,a.bytes);
 if(loading&&a.cancel){a.source_valid=false;return;}
 a.source_valid=true;
 ++a.generation;invalidate_result();a.last="source_ready";a.job=IDLE;
}
void app_init(void)
{
 analog_init();memset(&a,0,sizeof(a));memset(&d,0,sizeof(d));memset(&f,0,sizeof(f));memset(&control,0,sizeof(control));act_effect_init(&a.effects);a.last="boot";a.path="none";
}
void app_stop(void)
{
 a.cancel=true;
 a.auto_show=false;a.scan_display=false;
 if(a.job==UPLOAD||a.job==SD_LOAD)a.source_valid=false;
 if(a.job==PROCESS||a.job==LOOP||a.job==EXTERNAL)invalidate_result();
 platform_loop_stop();analog_stop();
 if(busy())a.last="stopped";
 a.job=IDLE;
}
void app_host_stop(void)
{
 d.enabled=false;d.awaiting_capture=false;d.saving=false;control.selecting=false;
 if(f.requested||f.capturing||f.saving||(f.state>=1u&&f.state<=3u)){f.state=5u;f.reason="cancelled";}
 f.requested=f.capturing=f.saving=false;f.shown_until=0u;app_stop();
}
void app_summary(char *out,size_t cap)
{
 text_buf b={out,0,cap};add(&b," mode=");add(&b,busy()?"busy":"idle");
 field(&b," job=",(uint32_t)a.job);add(&b," last=");add(&b,a.last);
 field(&b," source=",a.source_valid?1u:0u);field(&b," valid=",a.result_valid?1u:0u);
 field(&b," raw=",a.raw_valid?1u:0u);field(&b," width=",a.width);field(&b," height=",a.height);
 field(&b," generation=",a.generation);field(&b," frame=",a.frame);
 field(&b," src_crc=",a.src_crc);field(&b," out_crc=",a.out_crc);field(&b," raw_crc=",a.raw_crc);
 field(&b," elapsed_ms=",a.elapsed);field(&b," position=",a.position);
 field(&b," files=",a.names_count);field(&b," truncated=",a.names_truncated?1u:0u);
 add(&b," path=");add(&b,a.path);add(&b," lcd=");add(&b,a.lcd?"write_ready":"off");
 add(&b," sd=");add(&b,a.sd?"mounted":"off");field(&b," effect=",(uint32_t)a.effects.config.kind);
 field(&b," gain=",(uint32_t)a.effects.config.gain_q8);add(&b," offset=");
 int32_t offset=a.effects.config.offset;if(offset<0){add(&b,"-");offset=-offset;}num(&b,(uint32_t)offset);
 field(&b," mono=",a.effects.config.monochrome?1u:0u);
 field(&b," bits=",a.effects.config.posterize_bits);field(&b," noise=",a.effects.config.noise_amplitude);
 field(&b," loop_fault=",platform_loop_fault());
 field(&b," scan_rows=",a.scan_rows);
 field(&b," software_effect_applied=",eq(a.path,"software")||eq(a.path,"pa4_dac_adc")?1u:0u);
}
static bool dimensions(uint32_t w,uint32_t h){return w&&h&&w<=APP_WIDTH&&h<=APP_HEIGHT;}
static bool filename(const char *s)
{
 size_t n=strlen(s);if(n<5u||n>12u||!eq(s+n-4u,".BMP"))return false;
 if(n-4u>8u)return false;
 for(size_t i=0;i<n-4u;++i)if(!((s[i]>='A'&&s[i]<='Z')||(s[i]>='0'&&s[i]<='9')||s[i]=='_'))return false;
 return true;
}
static void start(job_kind job){a.cancel=false;a.job=job;a.started=platform_ms();a.last_activity=a.started;a.position=0;a.last="running";a.out_acc=a.raw_acc=UINT32_MAX;}
static void generate(uint32_t w,uint32_t h,bool bars)
{
 a.width=w;a.height=h;
 for(uint32_t y=0;y<h;++y)for(uint32_t x=0;x<w;++x){
  uint32_t i=(y*w+x)*3u;
  if(bars){uint32_t band=x*8u/w;source[i]=(band&1u)?255u:0u;source[i+1u]=(band&2u)?255u:0u;source[i+2u]=(band&4u)?255u:0u;}
  else{source[i]=(uint8_t)(w>1u?x*255u/(w-1u):0u);source[i+1u]=(uint8_t)(h>1u?y*255u/(h-1u):0u);source[i+2u]=(uint8_t)((x+y)&255u);}
 }
 complete_source();
}
static bool scan_io_done(bool ok)
{
 bool healthy=!a.scan_drawing||(analog_run()&&!analog_hw_fault());
 a.scan_drawing=false;a.io_inflight=false;
 if(!ok||a.cancel||!healthy){app_stop();a.last="scan_display_failed";return false;}
 return true;
}
static bool scan_caption(bool complete)
{
 char detail[54];text_buf line={detail,0,sizeof(detail)};
 add(&line,complete?"FRAME ":"SWEEP ");num(&line,a.frame+1u);
 add(&line,complete?" COMPLETE":" - PARTIAL UNTIL COMPLETE");
 if(f.requested){line.n=0;add(&line,"FINAL QUEUED - KEEP KNOBS STILL");}
 else if((int32_t)(f.notice_until-platform_ms())>0){line.n=0;add(&line,"FINAL UNAVAILABLE - WAIT / CHECK SOURCE");}
 else if(a.button_save&&a.save_requested){line.n=0;add(&line,"SAVE QUEUED - KEEP CARD INSERTED");}
 else if(a.button_save&&(int32_t)(a.note_until-platform_ms())>0){
  line.n=0;
  if(a.save_state==2u){add(&line,"SAVED ");add(&line,a.saved_name);add(&line," - REMOVE OK");}
  else add(&line,"SAVE FAILED - INSERT SD / USER TO RETRY");
 }else if(a.button_save&&!a.sd){add(&line," - SD REMOVABLE");}
 if(control.selecting){line.n=0;add(&line,"NOISE ");add(&line,noise_name(control.draft));add(&line," - RELEASE TO SELECT");}
 else if(control.bypass!=control.active_bypass||control.brightness!=control.active_brightness||(!control.bypass&&control.noise!=control.active_noise)){
  line.n=0;add(&line,"NEXT: ");add(&line,control.bypass?"BYPASS":"FX");add(&line," NOISE ");add(&line,noise_name(control.bypass?0u:control.noise));add(&line," B:");add(&line,brightness_name(control.brightness));
 }
 char heading[54];text_buf h={heading,0,sizeof(heading)};
 add(&h,control.active_bypass?"BYPASS":"FX");add(&h," NOISE ");add(&h,noise_name(control.active_noise));add(&h," B:");add(&h,brightness_name(control.active_brightness));add(&h," - UNCALIBRATED");
 control.dirty=false;
 a.io_inflight=true;a.scan_drawing=!complete;
 bool ok=act_lcd_text_line(0u,d.enabled?heading:a.width==160u?"LIVE 160 X 120 - UNCALIBRATED":a.width==80u?"LIVE 80 X 60 - UNCALIBRATED":"LIVE 40 X 30 - UNCALIBRATED",0xffffu);
 if(ok&&!a.cancel)ok=act_lcd_text_line(1u,detail,0xffffu);
 return scan_io_done(ok);
}
static bool scan_row(uint32_t row)
{
 if(control.dirty&&!scan_caption(false))return false;
 /* Top16 display rows retain the truthful partial/complete caption. Source,
    rendered and raw buffers still contain every sampled pixel. */
 if(row*a.scale<16u)return true;
 /* A blank failed sweep must not erase the retained visible image row by row.
    Legitimate zero rows are flushed after a nonblank complete frame. */
 if(d.enabled&&d.awaiting_capture){
  bool nonzero=false;
  for(uint32_t i=row*a.width*3u;i<(row+1u)*a.width*3u;++i)if(result_rgb[i]>=16u){nonzero=true;break;}
  if(!nonzero){d.held_rows=true;return true;}
 }
 a.io_inflight=true;a.scan_drawing=true;
 bool ok=act_lcd_blit_rgb888_rows(result_rgb,a.width,a.height,a.scale,row,1u);
 if(!scan_io_done(ok))return false;
 ++a.scan_rows;return true;
}
void app_command(char **v,size_t n,char reply[APP_REPLY])
{
 text_buf b={reply,0,APP_REPLY};add(&b,"ERR command");
 if(n==1u&&eq(v[0],"FINAL_STATUS")){
  b.n=0;add(&b,"OK final");field(&b," available=",f.source_valid?1u:0u);
  field(&b," width=",f.width);field(&b," height=",f.height);field(&b," source_crc=",f.source_crc);
  field(&b," state=",f.state);add(&b," reason=");add(&b,f.reason?f.reason:"none");
  field(&b," frame=",f.frame);field(&b," raw_crc=",f.raw_crc);field(&b," out_crc=",f.out_crc);
  field(&b," capture_ms=",f.capture_ms);field(&b," renders=",f.renders);field(&b," saves=",f.saves);
  field(&b," retained=",a.raw_valid&&a.frame==f.frame&&a.raw_crc==f.raw_crc?1u:0u);
  add(&b," filename=");add(&b,f.filename[0]?f.filename:"none");return;
 }
 if((n==1u||n==2u)&&eq(v[0],"DEMO_FINAL")){
  if((n==1u||eq(v[1],"HOLD"))&&final_request(n==2u)){b.n=0;add(&b,"OK final_queued");}return;
 }
 if(n==1u&&eq(v[0],"DEMO_RECOVERY")){
  b.n=0;add(&b,"OK recovery");field(&b," attempts=",d.recoveries);field(&b," stage=",d.recovery_stage);
  field(&b," pending=",d.recover_pending?1u:0u);field(&b," direct_mask=",d.direct_mask);field(&b," effects_mask=",d.effects_mask);
  add(&b," status=");add(&b,d.recovery_status?d.recovery_status:"none");
  const char *names[2][3]={{" direct_r="," direct_g="," direct_b="},{" effects_r="," effects_g="," effects_b="}};
  for(unsigned k=0;k<2u;++k)for(unsigned c=0;c<3u;++c){add(&b,names[k][c]);num(&b,d.probe_low[k][c]);add(&b,",");num(&b,d.probe_high[k][c]);}
  add(&b," scope=gross_response_not_calibration");return;
 }
 if(n==1u&&eq(v[0],"DEMO_CONTROLS")){
  b.n=0;add(&b,"OK controls");field(&b," bypass=",control.bypass);field(&b," noise=",control.noise);
  field(&b," active_bypass=",control.active_bypass);field(&b," active_noise=",control.active_noise);
  field(&b," good_bypass=",control.good_bypass);field(&b," good_noise=",control.good_noise);
  field(&b," brightness=",control.brightness);field(&b," active_brightness=",control.active_brightness);field(&b," good_brightness=",control.good_brightness);
  field(&b," brightness_code=",brightness_code(control.brightness));
  field(&b," selecting=",control.selecting);field(&b," draft=",control.draft);return;
 }
 if(n==2u&&eq(v[0],"DEMO_CONTROL")){
  if(!d.enabled||f.requested||f.capturing||f.saving||f.shown_until||d.saving||a.job==SD_SAVE_NEXT)return;
  if(eq(v[1],"bypass"))app_button_double();
  else if(eq(v[1],"brightness"))app_button_triple();
  else if(eq(v[1],"up")){if(control.noise<3u)++control.noise;}
  else if(eq(v[1],"down")){if(control.noise)--control.noise;}
  else if(eq(v[1],"clear"))control.noise=0u;
  else return;
  control.dirty=true;b.n=0;add(&b,"OK control_queued");return;
 }
 if(n==1u&&eq(v[0],"DEMO_STATUS")){
  b.n=0;add(&b,"OK demo");field(&b," enabled=",d.enabled?1u:0u);
  field(&b," width=",d.width);field(&b," height=",d.height);
  field(&b," fallback=",d.fallback?1u:0u);field(&b," good_crc=",d.good_crc);field(&b," good_frame=",d.good_frame);
  field(&b," successes=",d.successes);field(&b," blank_frames=",d.blank_frames);field(&b," failures=",d.failures);
  field(&b," dark_frames=",d.dark_frames);field(&b," recoveries=",d.recoveries);
  field(&b," card_known=",d.card_known?1u:0u);field(&b," card_present=",d.card_present?1u:0u);field(&b," insertions=",d.card_insertions);
  add(&b," source_origin=");add(&b,d.source_origin?d.source_origin:"none");
  add(&b," fallback_origin=");add(&b,d.good_analog?"last_good_analog":"saved_or_source_preview");
  add(&b," reason=");add(&b,d.reason?d.reason:"none");return;
 }
 if(n==1u&&eq(v[0],"DEMO_START")&&!busy()){
  if(app_demo_start()){b.n=0;add(&b,"OK standalone_started");}return;
 }
 if(n==1u&&eq(v[0],"CAPS")){b.n=0;add(&b,"OK caps max_width=320 max_height=240 loop_max_pixels=19200 chunk=96 display=ili9341 storage=fat16_fat32_bmp24 touch=not_enabled analog=header_bypass_v1 external_max_pixels=76800 raw_max_pixels=19200 display_scales=1,2,4,8 progressive_scan=1");return;}
 if(n==1u&&eq(v[0],"FRAME")){b.n=0;add(&b,"OK frame");app_summary(reply+b.n,APP_REPLY-b.n);return;}
 if(n==1u&&eq(v[0],"SD_MEDIA")){
  b.n=0;add(&b,"OK media");field(&b," known=",a.media_known?1u:0u);
  field(&b," available=",a.media_available?1u:0u);return;
 }
 if(n==1u&&eq(v[0],"BUTTON")){
  b.n=0;add(&b,"OK button");field(&b," count=",a.button_count);
  add(&b,a.button_save?" action=save":a.button_monitor?" action=monitor":" action=software");return;
 }
 if(n==1u&&eq(v[0],"SD_SAVE_STATUS")){
  b.n=0;add(&b,"OK save state=");add(&b,a.save_state==1u?"saving":a.save_state==2u?"saved":a.save_state==3u?"failed":"none");
  add(&b," filename=");add(&b,a.saved_name[0]?a.saved_name:"none");
  add(&b," origin=");add(&b,a.save_origin?a.save_origin:"none");
  field(&b," frame=",a.save_frame);field(&b," crc=",a.save_crc);
  field(&b," button_count=",a.save_button_count);
  field(&b," width=",a.save_width);field(&b," height=",a.save_height);
  field(&b," removable=",!busy()&&!a.sd&&!a.save_requested?1u:0u);return;
 }
 if(analog_command(v,n,reply,APP_REPLY,a.job!=IDLE||a.io_inflight)){
  if(reply[0]=='O'){
   if(eq(v[0],"ADAPTER_OUTPUT_HOLD")||eq(v[0],"ADC3_REFERENCE")||eq(v[0],"ADAPTER_TEST")||eq(v[0],"ADAPTER_BASELINE")||eq(v[0],"ADAPTER_SWEEP")||eq(v[0],"ADAPTER_HOLD")){a.cancel=false;a.started=platform_ms();}
   if(eq(v[0],"ANALOG_CAL_LOAD")||eq(v[0],"ANALOG_CAL_CLEAR"))invalidate_result();
  }return;
 }
 if(busy()){b.n=0;add(&b,"ERR busy");return;}
 if(n==2u&&eq(v[0],"BUTTON")&&(eq(v[1],"monitor")||eq(v[1],"software")||eq(v[1],"save"))){
  a.button_save=eq(v[1],"save");a.button_monitor=eq(v[1],"monitor")||a.button_save;
  a.save_requested=false;
  b.n=0;add(&b,"OK button");field(&b," count=",a.button_count);return;
 }
 if(n==1u&&eq(v[0],"DOWNSAMPLE2")&&a.source_valid&&a.width>=2u&&a.height>=2u&&!(a.width&1u)&&!(a.height&1u)){
  uint32_t w=a.width/2u,h=a.height/2u;
  /* Forward compaction: every destination precedes unread source pixels. */
  for(uint32_t y=0;y<h;++y)for(uint32_t x=0;x<w;++x)for(unsigned c=0;c<3u;++c){
   uint32_t i=(2u*y*a.width+2u*x)*3u+c;
   uint32_t sum=(uint32_t)source[i]+source[i+3u]+source[i+a.width*3u]+source[i+a.width*3u+3u];
   source[(y*w+x)*3u+c]=(uint8_t)((sum+2u)/4u);
  }
  a.width=w;a.height=h;complete_source();b.n=0;add(&b,"OK downsampled");return;
 }
 if(n==4u&&eq(v[0],"PATTERN")){
  uint32_t w,h;if(u32(v[2],&w)&&u32(v[3],&h)&&dimensions(w,h)&&(eq(v[1],"ramp")||eq(v[1],"bars"))){
   generate(w,h,eq(v[1],"bars"));b.n=0;add(&b,"OK pattern");}return;
 }
 if(n==3u&&eq(v[0],"BEGIN")){
  uint32_t w,h;if(u32(v[1],&w)&&u32(v[2],&h)&&dimensions(w,h)){
   a.width=w;a.height=h;a.bytes=w*h*3u;a.received=0;a.source_valid=false;invalidate_result();start(UPLOAD);
   b.n=0;add(&b,"OK begin");}return;
 }
 if(n==7u&&eq(v[0],"EFFECT")){
  uint32_t kind,mono,bits,noise;int32_t gain,offset;
  if(u32(v[1],&kind)&&kind<=3u&&i32(v[2],&gain)&&gain>=0&&gain<=1024&&i32(v[3],&offset)&&offset>=-255&&offset<=255&&u32(v[4],&mono)&&mono<=1u&&u32(v[5],&bits)&&bits>=1u&&bits<=8u&&u32(v[6],&noise)&&noise<=127u){
   act_effect_config c={(act_effect_kind)kind,(int16_t)gain,(int16_t)offset,mono!=0u,(uint8_t)bits,(uint8_t)noise};
   if(act_effect_configure(&a.effects,&c)){invalidate_result();b.n=0;add(&b,"OK effect");}
  }return;
 }
 if(n==2u&&eq(v[0],"PROCESS")&&a.source_valid){
  bool scan=eq(v[1],"scan"),loop=eq(v[1],"loopback"),external=eq(v[1],"external")||scan;
  if(scan&&(!a.lcd||!eq(analog_render_path(),ANALOG_PATH_NOMINAL)||
    !((a.width==40u&&a.height==30u)||(a.width==80u&&a.height==60u)||(a.width==160u&&a.height==120u))))return;
  if(eq(v[1],"software")||external||(loop&&a.width*a.height<=19200u)){
   a.scan_display=scan;a.scan_rows=0u;
   if(scan)a.scale=APP_WIDTH/a.width;
   invalidate_result();a.effects.noise_state=0x1a11c0deu;a.path=external?analog_render_path():loop?"pa4_dac_adc":"software";
   start(external?EXTERNAL:loop?LOOP:PROCESS);
   if(external){a.io_inflight=true;bool ok=analog_external_begin();a.io_inflight=false;if(!ok||a.cancel){app_stop();a.last="effects_init_failed";return;}}
   if(scan&&!scan_caption(false))return;
   if(loop&&!platform_loop_start()){a.job=IDLE;a.last="analog_init_failed";platform_loop_stop();return;}
   b.n=0;add(&b,"OK processing");
  }return;
 }
 if(n==4u&&eq(v[0],"READ")){
  uint32_t offset,count;const uint8_t *p=0;uint32_t size=0;
  if(eq(v[1],"source")&&a.source_valid){p=source;size=a.bytes;}
  if(eq(v[1],"result")&&a.result_valid){p=result_rgb;size=a.bytes;}
  if(eq(v[1],"raw")&&a.raw_valid){p=(const uint8_t *)raw_samples;size=a.bytes*2u;}
  if(p&&u32(v[2],&offset)&&u32(v[3],&count)&&count&&count<=96u&&offset<=size&&count<=size-offset){
   b.n=0;add(&b,"OK data");field(&b," offset=",offset);field(&b," count=",count);field(&b," frame=",a.frame);field(&b," generation=",a.generation);add(&b," hex=");for(uint32_t i=0;i<count;++i)hexbyte(&b,p[offset+i]);
  }return;
 }
 if(n==1u&&eq(v[0],"UI_OFF")){a.ui=a.lcd=a.sd=false;platform_ui_off();b.n=0;add(&b,"OK ui_off");return;}
 if(n==2u&&eq(v[0],"UI_ARM")&&eq(v[1],"ILI9341")){
  a.lcd=a.sd=false;a.ui=platform_ui_arm();if(a.ui){b.n=0;add(&b,"OK ui_armed");}return;
 }
 if(n==1u&&eq(v[0],"LCD_INIT")&&a.ui){start(LCD_INIT);b.n=0;add(&b,"OK queued");return;}
 if(n==2u&&eq(v[0],"SHOW")&&a.lcd){
  bool src=eq(v[1],"source")||eq(v[1],"source2x")||eq(v[1],"source4x")||eq(v[1],"source8x");
  bool dst=eq(v[1],"result")||eq(v[1],"result2x")||eq(v[1],"result4x")||eq(v[1],"result8x");
  a.scale=eq(v[1],"source8x")||eq(v[1],"result8x")?8u:
   eq(v[1],"source4x")||eq(v[1],"result4x")?4u:
   eq(v[1],"source2x")||eq(v[1],"result2x")?2u:1u;
  if((src||dst)&&(a.width>APP_WIDTH/a.scale||a.height>APP_HEIGHT/a.scale))return;
  if(src&&a.source_valid)start(LCD_SOURCE);
  else if(dst&&a.result_valid)start(LCD_RESULT);
  else if(eq(v[1],"bars"))start(LCD_BARS);else return;
  b.n=0;add(&b,"OK queued");return;
 }
 if(n==1u&&eq(v[0],"SD_MOUNT")&&a.ui){start(SD_MOUNT);b.n=0;add(&b,"OK queued");return;}
 if(n==1u&&eq(v[0],"SD_EJECT")&&a.ui){start(SD_EJECT);b.n=0;add(&b,"OK queued");return;}
 if(n==1u&&eq(v[0],"SD_PROBE")&&a.ui){a.media_known=false;start(SD_PROBE);b.n=0;add(&b,"OK queued");return;}
 if(n==1u&&eq(v[0],"SD_SAVE_NEXT")&&a.ui&&a.lcd&&a.result_valid&&
    (eq(a.path,ANALOG_PATH_NOMINAL)||eq(a.path,ANALOG_PATH_RELATIVE))){
  a.save_scale=1u;
  for(uint32_t s=2u;s<=8u;s*=2u)if(a.width*s==APP_WIDTH&&a.height*s==APP_HEIGHT)a.save_scale=s;
  a.save_frame=a.frame;a.save_crc=a.out_crc;a.save_width=a.width*a.save_scale;a.save_height=a.height*a.save_scale;
  a.save_origin="live_capture";
  a.saved_name[0]=0;a.save_state=1u;a.save_requested=false;a.save_button_count=a.button_count;
  start(SD_SAVE_NEXT);b.n=0;add(&b,"OK queued");return;
 }
 if(n==1u&&eq(v[0],"SD_LIST")&&a.sd){start(SD_LIST);b.n=0;add(&b,"OK queued");return;}
 if(n==2u&&eq(v[0],"SD_NAME")){
  uint32_t index;if(u32(v[1],&index)&&index<a.names_count){b.n=0;add(&b,"OK name filename=");add(&b,a.names[index]);field(&b," count=",a.names_count);field(&b," truncated=",a.names_truncated?1u:0u);}return;
 }
 if(n==2u&&(eq(v[0],"SD_LOAD")||eq(v[0],"SD_SAVE"))&&a.sd&&filename(v[1])){
  bool load=eq(v[0],"SD_LOAD");if(!load&&!a.result_valid)return;
  memcpy(a.filename,v[1],strlen(v[1])+1u);
  if(load){a.source_valid=false;invalidate_result();}start(load?SD_LOAD:SD_SAVE);
  b.n=0;add(&b,"OK queued");return;
 }
}
/* Upload commands have exclusive ownership and explicit contiguous offsets. */
void app_upload_command(char **v,size_t n,char reply[APP_REPLY]);
void app_upload_command(char **v,size_t n,char reply[APP_REPLY])
{
 if(a.job!=UPLOAD){app_command(v,n,reply);return;}
 text_buf b={reply,0,APP_REPLY};add(&b,"ERR upload");
 if(n==3u&&eq(v[0],"PUT")){
  uint32_t offset;size_t len=strlen(v[2]);
  if(!u32(v[1],&offset)||offset!=a.received||!len||len%2u||len>192u||len/2u>a.bytes-a.received)return;
  for(size_t i=0;i<len;++i)if(unhex(v[2][i])<0)return;
  for(size_t i=0;i<len/2u;++i)source[a.received++]=(uint8_t)((unsigned)unhex(v[2][i*2u])*16u+(unsigned)unhex(v[2][i*2u+1u]));
  a.last_activity=platform_ms();b.n=0;add(&b,"OK uploaded");field(&b," received=",a.received);return;
 }
 if(n==2u&&eq(v[0],"COMMIT")){
  uint32_t crc;if(u32(v[1],&crc)&&a.received==a.bytes&&app_crc(source,a.bytes)==crc){complete_source();b.n=0;add(&b,"OK committed");}else app_stop();return;
 }
 if(n==1u&&eq(v[0],"FRAME")){app_command(v,n,reply);return;}
}
static bool control_allowed(void)
{return d.enabled&&!f.requested&&!f.capturing&&!f.saving&&!f.shown_until&&!d.saving&&a.job!=SD_SAVE_NEXT;}
void app_button_double(void)
{
 if(!control_allowed())return;
 control.bypass=!control.bypass;control.dirty=true;
}
void app_button_triple(void)
{
 if(!control_allowed())return;
 control.brightness=(control.brightness+1u)%BRIGHTNESS_PRESETS;control.dirty=true;
}
void app_button_noise_step(void)
{
 if(!control_allowed())return;
 if(!control.selecting)control.draft=control.noise;
 control.selecting=true;control.draft=(control.draft+1u)%4u;control.dirty=true;
}
void app_button_noise_commit(void)
{
 if(!control.selecting)return;
 control.selecting=false;
 if(control_allowed())control.noise=control.draft;
 control.dirty=true;
}
void app_button_long(void)
{
 if(f.requested||f.capturing||f.saving||f.shown_until||d.saving)return;
 if(a.button_monitor)++a.button_count;
 if(d.enabled&&!final_request(false)&&f.state!=1u&&f.state!=2u&&f.state!=3u){
  f.state=5u;f.reason="unavailable";f.notice_until=platform_ms()+5000u;
 }
}
void app_button(void)
{
 if(f.requested||f.capturing||f.saving||f.shown_until)return;
 if(a.button_save&&a.job==SD_SAVE_NEXT)return; /* Debounced presses while saving coalesce. */
 if(a.button_monitor)++a.button_count;
 /* Save mode only latches the request. The active owner saves a completed
    displayed frame; a press never tears/aborts SD I/O. */
 if(a.button_save){a.save_requested=true;return;}
 if(busy()){app_stop();return;}
 if(a.button_monitor)return;
 if(!a.source_valid)return;
 a.effects.config.kind=(act_effect_kind)(((unsigned)a.effects.config.kind+1u)%4u);
 a.effects.config.gain_q8=384;a.effects.config.offset=0;a.effects.config.posterize_bits=4u;
 a.effects.config.monochrome=false;a.effects.config.noise_amplitude=0u;
 a.auto_show=a.lcd;a.scale=1u;
 invalidate_result();a.effects.noise_state=0x1a11c0deu;a.path="software";start(PROCESS);
}
void app_tick(uint32_t now)
{
 analog_tick(now);
 if(a.job==IDLE){if(d.enabled&&!a.io_inflight&&!analog_busy())demo_tick(now);return;}
 if((uint32_t)(now-a.started)>(a.job==UPLOAD?300000u:30000u)||(a.job==UPLOAD&&(uint32_t)(now-a.last_activity)>2000u)){
  app_stop();a.last="job_timeout";return;
 }
 if(a.job==UPLOAD)return;
 if(a.job==PROCESS||a.job==LOOP||a.job==EXTERNAL){
  bool loop=a.job==LOOP,external=a.job==EXTERNAL,has_raw=loop||external;unsigned budget=external?4u:has_raw?1u:32u;
  while(budget--&&a.position<a.bytes){
   uint8_t rgb[3];uint16_t external_raw[3];
   if(external&&a.position%(a.width*3u)==0u){a.io_inflight=true;bool ok=analog_external_row_begin(source+a.position);a.io_inflight=false;if(!ok||a.cancel){app_stop();a.last="row_init_failed";return;}}
   if(external){a.io_inflight=true;bool ok=analog_external_pixel(source+a.position,external_raw,rgb);a.io_inflight=false;if(!ok||a.cancel){app_stop();a.last="effects_sample_failed";return;}}
   else act_effect_process(&a.effects,source+a.position,rgb);
   for(unsigned c=0;c<3u;++c){
    if(loop){uint16_t raw;uint16_t code=(uint16_t)(512u+((uint32_t)rgb[c]*3071u+127u)/255u);
     if(!platform_loop_sample(code,&raw)){app_stop();a.last="analog_sample_failed";return;}
     raw_samples[a.position+c]=raw;
     a.raw_acc=crc_update(a.raw_acc,(uint8_t)raw);a.raw_acc=crc_update(a.raw_acc,(uint8_t)(raw>>8u));
     int32_t value=((int32_t)raw-8194)*255/49147;result_rgb[a.position+c]=(uint8_t)(value<0?0:value>255?255:value);
    }else {result_rgb[a.position+c]=rgb[c];if(external){
     uint16_t value=external_raw[c];if(a.bytes<=APP_RAW_SAMPLES)raw_samples[a.position+c]=value;
     a.raw_acc=crc_update(a.raw_acc,(uint8_t)value);a.raw_acc=crc_update(a.raw_acc,(uint8_t)(value>>8u));
    }}
    a.out_acc=crc_update(a.out_acc,result_rgb[a.position+c]);
    if(d.enabled&&d.awaiting_capture&&result_rgb[a.position+c])d.any=true;
   }
   a.position+=3u;
   if(a.scan_display&&a.position%(a.width*3u)==0u&&!scan_row(a.position/(a.width*3u)-1u))return;
  }
  if(a.position==a.bytes){platform_loop_stop();if(external)analog_external_end();
   if(a.scan_display&&!scan_caption(true))return;
   a.scan_display=false;a.out_crc=~a.out_acc;a.raw_valid=has_raw&&a.bytes<=APP_RAW_SAMPLES;
   a.raw_crc=has_raw?~a.raw_acc:0u;
   a.result_valid=true;++a.frame;a.elapsed=platform_ms()-a.started;a.last="frame_ready";a.job=IDLE;
   if(a.auto_show){a.auto_show=false;start(LCD_RESULT);}
  }return;
 }
 /* Slow optional peripherals pump only the serial frontend, never app_tick. */
 job_kind job=a.job;bool ok=false;
 a.io_inflight=true; /* STOP cannot admit another operation before this stack unwinds. */
 if(job==LCD_INIT){ok=act_lcd_init();a.lcd=ok;}
 if(job==LCD_SOURCE||job==LCD_RESULT){
  const uint8_t *p=job==LCD_SOURCE?source:result_rgb;
  ok=act_lcd_blit_rgb888_scaled(p,a.width,a.height,a.scale);
  if(ok&&a.scale>1u){
   const char *label=job==LCD_SOURCE?"SOURCE - NOT A CAPTURE":
    eq(a.path,"software")?"SOFTWARE RESULT":eq(a.path,"pa4_dac_adc")?"INTERNAL LOOPBACK":
    eq(a.path,ANALOG_PATH_NOMINAL)?"HARDWARE CAPTURE - UNCALIBRATED":"HARDWARE CAPTURE - RELATIVE";
   ok=act_lcd_text_line(0u,label,0xffffu);
   if(ok&&a.scale>=4u&&job==LCD_RESULT){
    char detail[54];text_buf line={detail,0,sizeof(detail)};
    add(&line,"FRAME ");num(&line,a.frame);add(&line," - LAST COMPLETE CAPTURE");
    ok=act_lcd_text_line(1u,detail,0xffffu);
   }
  }
 }
 if(job==LCD_BARS){ok=act_lcd_test_bars();}
 if(job==SD_MOUNT){
  /* A previous SAVED/REMOVABLE caption must not survive a new card read. */
  ok=!a.button_save||!a.lcd||act_lcd_text_line(1u,"READING SD - KEEP CARD INSERTED",0xffffu);
  ok=ok&&!a.cancel&&act_storage_mount();a.sd=ok;
 }
 if(job==SD_EJECT){ok=act_storage_unmount();a.sd=false;}
 if(job==SD_PROBE){
  /* Read-only availability poll: no file opens, writes, source or LCD edits. */
  bool available=act_storage_mount();
  bool closed=act_storage_unmount();a.sd=false;
  ok=closed&&!a.cancel;a.media_known=ok;a.media_available=ok&&available;
 }
 if(job==SD_LIST)ok=act_storage_list_images(a.names,&a.names_count,&a.names_truncated);
 if(job==SD_LOAD){uint32_t w=0,h=0;ok=act_storage_load_bmp(a.filename,source,&w,&h);
  if(ok&&!a.cancel&&dimensions(w,h)){a.width=w;a.height=h;complete_source();}else ok=false;}
 if(job==SD_SAVE)ok=act_storage_save_bmp(a.filename,result_rgb,a.width,a.height);
 if(job==SD_SAVE_NEXT){
  bool notice=act_lcd_text_line(1u,"SAVING - KEEP CARD INSERTED",0xffffu);
  ok=notice&&!a.cancel&&act_storage_mount();a.sd=ok;
  if(ok&&!a.cancel)ok=act_storage_save_next_bmp(a.saved_name,d.saving?demo_good:result_rgb,a.width,a.height,a.save_scale);
  bool closed=act_storage_unmount();a.sd=false;
  ok=ok&&closed&&!a.cancel;
  if(ok&&f.saving)ok=a.raw_valid&&a.frame==f.frame&&
   app_crc((const uint8_t *)raw_samples,a.bytes*2u)==f.raw_crc&&app_crc(result_rgb,a.bytes)==f.out_crc;
  ok=ok&&!a.cancel;a.save_state=ok?2u:3u;a.note_until=platform_ms()+5000u;
  if(!a.cancel){
   char message[54];text_buf msg={message,0,sizeof(message)};
   if(ok){add(&msg,"SAVED ");add(&msg,a.saved_name);add(&msg," - REMOVE OK");}
   else add(&msg,"SAVE FAILED - INSERT SD / USER TO RETRY");
   if(!act_lcd_text_line(1u,message,0xffffu))a.lcd=false;
  }
 }
 a.elapsed=platform_ms()-a.started;
 if(a.cancel){a.last="stopped";if(job==LCD_INIT)a.lcd=false;if(job==SD_MOUNT)a.sd=false;}
 else a.last=ok?"io_done":"io_failed";
 a.io_inflight=false;a.job=IDLE;
}

/* Autonomous owner for matching assembled ACT fixtures. All hardware
   stimulus still uses the existing arm, READY, STOP and watchdog machinery. */
/* Display-cache policy, NOT an electrical acceptance/calibration threshold.
   Require >=1% of pixels with a component >=16/255; isolated near-zero noise
   must not replace the recognizable retained image. */
static bool demo_visible(const uint8_t *pixels)
{
 unsigned visible=0u;
 for(unsigned i=0;i<d.bytes;i+=3u)
  if(pixels[i]>=16u||pixels[i+1u]>=16u||pixels[i+2u]>=16u)if(++visible>=d.width*d.height/100u)return true;
 return false;
}
static bool demo_due(uint32_t now,uint32_t deadline){return (int32_t)(now-deadline)>=0;}
static void demo_io_begin(void){a.cancel=false;a.started=platform_ms();a.io_inflight=true;}
static bool demo_io_end(bool ok){a.io_inflight=false;return ok&&d.enabled&&!a.cancel;}
static void demo_restore_source(void)
{
 memcpy(source,final_source,d.bytes);a.width=d.width;a.height=d.height;complete_source();
}
static bool demo_draw(void)
{
 if(!d.enabled||!a.lcd)return false;
 demo_io_begin();
 bool ok=act_lcd_blit_rgb888_scaled(demo_good,d.width,d.height,APP_WIDTH/d.width);
 if(ok&&!a.cancel)ok=act_lcd_text_line(0u,d.fallback?"FALLBACK - NOT LIVE":d.width==160u?"LIVE 160 X 120 - UNCALIBRATED":d.width==80u?"LIVE 80 X 60 - UNCALIBRATED":"LIVE 40 X 30 - UNCALIBRATED",0xffffu);
 const char *detail=eq(d.reason,"waiting_ready")?"WAITING FOR EFFECTS POWER / READY":
  eq(d.reason,"hardware_fault")?"ACQUISITION PAUSED - RETAINED IMAGE":
  eq(d.reason,"control_idle")?"SIGNAL CHECK - RETAINED IMAGE":
  eq(d.reason,"no_rgb")?"NO RGB RESPONSE - RETAINED IMAGE":
  eq(d.reason,"weak_rgb")?"IMAGE TOO DARK - RETAINED IMAGE":
  eq(d.reason,"recovering")?"CHECKING RGB - RETAINED IMAGE":
  eq(d.reason,"resuming")?"RGB CHECK DONE - RESUMING":
  eq(d.reason,"card_inserted")?"SD INSERTED - RESUMING":
  eq(d.reason,"live")?"LIVE - SD REMOVABLE":"SAVED PREVIEW - STARTING";
 char text[54];text_buf msg={text,0,sizeof(text)};
 if((int32_t)(a.note_until-platform_ms())>0){
  if(a.save_state==2u){add(&msg,"SAVED ");add(&msg,a.saved_name);add(&msg," - REMOVE OK");}
  else add(&msg,"SAVE FAILED - INSERT SD / USER TO RETRY");
  detail=text;
 }
 if(ok&&!a.cancel)ok=act_lcd_text_line(1u,detail,0xffffu);
 ok=demo_io_end(ok);if(!ok)a.lcd=false;return ok;
}
static void demo_fallback(const char *reason,bool redraw)
{
 if(!demo_visible(demo_good)){
  memcpy(demo_good,demo_original,d.bytes);d.good_crc=d.source_crc;d.good_frame=0u;d.good_analog=false;
 }
 bool changed=!d.fallback||!eq(d.reason,reason);
 d.fallback=true;d.reason=reason;
 if(changed||redraw)(void)demo_draw();
}
/* Reduce only if the actual source exceeds raw-frame capacity. Never enlarge
   low-resolution input into a claimed native capture. No cache changes until
   load/reduction/CRC succeeds, so cancellation preserves the previous source. */
static bool demo_reduce_photo(uint32_t *width,uint32_t *height)
{
 uint32_t w=*width,h=*height;
 if(!((w==320u&&h==240u)||(w==160u&&h==120u)||(w==80u&&h==60u)||(w==40u&&h==30u)))return false;
 while(w>160u){
  uint32_t nw=w/2u,nh=h/2u;
  for(uint32_t y=0;y<nh;++y){
   for(uint32_t x=0;x<nw;++x)for(unsigned c=0;c<3u;++c){
    if(((x*3u+c)&31u)==0u){platform_poll();if(app_cancelled()||!d.enabled)return false;}
    uint32_t i=(2u*y*w+2u*x)*3u+c;
    uint32_t sum=(uint32_t)source[i]+source[i+3u]+source[i+w*3u]+source[i+w*3u+3u];
    source[(y*nw+x)*3u+c]=(uint8_t)((sum+2u)/4u);
   }
   platform_poll();if(app_cancelled()||!d.enabled)return false;
  }
  w=nw;h=nh;
 }
 *width=w;*height=h;return true;
}
static void demo_media(void)
{
 bool first=d.load_pending,was_present=d.card_present,was_known=d.card_known;
 demo_io_begin();
 bool present=act_storage_mount();a.sd=present;
 bool inserted=present&&was_known&&!was_present;
 bool load=present&&(first||inserted);
 if(load){
  uint32_t w=0u,h=0u;a.source_valid=false;
  bool notice=act_lcd_text_line(1u,"READING SD - KEEP CARD INSERTED",0xffffu);
  if(!notice)a.lcd=false;
  bool ok=notice&&!a.cancel&&d.enabled&&act_storage_load_bmp("PHOTO.BMP",source,&w,&h);
  if(ok&&!a.cancel&&d.enabled)ok=demo_reduce_photo(&w,&h);
  if(ok&&!a.cancel&&d.enabled){
   uint32_t bytes=w*h*3u,crc=app_crc(source,bytes);
   if(!a.cancel&&d.enabled){
   if(crc!=d.source_crc||w!=d.width||h!=d.height){
    /* A different input gets its own honest source preview, never an edit
       of the previous displayed result. */
    memcpy(demo_good,source,bytes);d.good_crc=crc;d.good_frame=0u;d.good_analog=false;
   }
   memcpy(demo_original,source,bytes);
   d.width=w;d.height=h;d.bytes=bytes;
   f.width=w;f.height=h;f.source_valid=w>40u;
   d.source_crc=crc;d.source_origin="sd_photo";
   for(unsigned i=0;i<bytes;++i)final_source[i]=(uint8_t)(64u+source[i]/2u);
   /* complete_source below computes this drive CRC while servicing STOP. */
   }
  }
  demo_restore_source(); /* Also restores unchanged input after partial/invalid reads. */
  f.source_crc=a.src_crc;
 }
 bool closed=act_storage_unmount();a.sd=false;
 bool ok=demo_io_end(closed);
 if(!d.enabled)return;
 d.card_known=ok;d.card_present=ok&&present;a.media_known=ok;a.media_available=d.card_present;
 d.load_pending=false;d.next_card=platform_ms()+2000u;
 if(inserted&&ok)++d.card_insertions;
 if((first||inserted)&&ok){
  demo_fallback(inserted?"card_inserted":"starting",true);
  d.recover_pending=true;d.recovery_stage=0u;d.ready_seen=false;d.next_scan=platform_ms();
  /* Card hot insertion may disturb the shared display bus: reinitialize and
     redraw the retained image before automatic analog recovery. */
  if(inserted)a.lcd=false;
 }
}
bool app_demo_start(void)
{
#ifdef APP_HOST_TEST
 if(!analog_hw_uid_matches("test"))return false;
#endif
 /* The standalone demo supports matching NUCLEO-H753ZI fixtures, not one MCU UID. */
 if(busy())return false;
 app_stop();a.cancel=false;
 if(!d.assets){
  d.width=DEMO_WIDTH;d.height=DEMO_HEIGHT;d.bytes=DEMO_BYTES;
  memcpy(demo_original,demo_photo,DEMO_BYTES);
  for(unsigned i=0;i<DEMO_BYTES;++i)final_source[i]=(uint8_t)(64u+demo_photo[i]/2u);
  memcpy(demo_good,demo_saved_preview,DEMO_BYTES);d.good_crc=app_crc(demo_good,DEMO_BYTES);
  d.source_crc=app_crc(demo_photo,DEMO_BYTES);d.source_origin="builtin_photo";d.assets=true;
 }
 f.requested=f.capturing=f.saving=f.hold_after=false;f.shown_until=0u;
 d.enabled=true;d.load_pending=true;d.recover_pending=true;d.recovery_stage=0u;d.awaiting_capture=d.saving=d.ready_seen=false;
 d.fallback=true;d.reason="starting";d.next_scan=d.next_card=d.next_ui=platform_ms();
 demo_restore_source();a.button_monitor=a.button_save=true;a.save_requested=false;
 /* Every boot/resume redraws the retained image before touching the card. */
 a.lcd=false;return true;
}
/* Run only after idle/READY/fault gates. No source/result/display buffers are
   used for stimulus; a failed check cannot become a displayed or saved photo. */
static bool demo_probe(bool bypass,uint32_t *mask)
{
 char reply[APP_REPLY];char *clear[]={"ANALOG_CAL_CLEAR"};
 char *arm[]={"ANALOG_ARM","effects","3300",bypass?"1":"0","500","IDC_VERIFIED"};
 *mask=0u;demo_io_begin();
 bool ok=analog_command(clear,1u,reply,sizeof(reply),false)&&reply[0]=='O';
 if(ok)ok=analog_command(arm,6u,reply,sizeof(reply),false)&&reply[0]=='O';
 if(ok)ok=analog_external_begin();
 uint32_t sums[2][3]={{0u}};
 for(unsigned i=0u;ok&&i<64u;++i){
  unsigned high=(i/4u)&1u;uint8_t v=high?192u:64u;
  uint8_t pixel[3]={v,v,v},rendered[3];uint16_t raw[3];
  ok=d.enabled&&!a.cancel&&analog_external_pixel(pixel,raw,rendered);
  if(ok&&(i%4u)>=2u)for(unsigned c=0;c<3u;++c)sums[high][c]+=raw[c];
  platform_poll();if(a.cancel||!d.enabled)ok=false;
 }
 analog_external_end();analog_stop();ok=demo_io_end(ok);
 if(ok){
  unsigned phase=bypass?0u:1u;
  for(unsigned c=0;c<3u;++c){
   uint32_t lo=sums[0][c]/16u,hi=sums[1][c]/16u;
   d.probe_low[phase][c]=lo;d.probe_high[phase][c]=hi;
   /* Broad gross-response screen from the existing diagnostic; no fitting. */
   if(hi>=lo+1000u&&hi<=lo+12000u&&hi<65000u)*mask|=1u<<c;
  }
 }
 return ok;
}
static void demo_recover(uint32_t now)
{
 if(d.recovery_stage==0u){
  ++d.recoveries;d.direct_mask=d.effects_mask=0u;
  memset(d.probe_low,0,sizeof(d.probe_low));memset(d.probe_high,0,sizeof(d.probe_high));
  d.recovery_status="checking_direct";d.recovery_stage=1u;d.recovery_due=now+250u;
  analog_stop();demo_fallback("recovering",true);return;
 }
 if(!demo_due(now,d.recovery_due))return;
 bool direct=d.recovery_stage==1u;
 bool ok=demo_probe(direct,direct?&d.direct_mask:&d.effects_mask);
 if(!d.enabled)return; /* STOP during a probe permanently relinquishes ownership. */
 if(ok&&direct&&d.direct_mask==7u){
  d.recovery_stage=2u;d.recovery_status="checking_effects";d.recovery_due=platform_ms()+250u;return;
 }
 d.recover_pending=false;d.recovery_stage=0u;d.next_recovery=platform_ms()+15000u;
 d.ready_seen=false;d.next_scan=platform_ms()+250u;
 d.recovery_status=!ok?"interrupted":d.direct_mask!=7u?"direct_missing":d.effects_mask==7u?"both_respond":"effects_weak";
 demo_fallback(analog_hw_fault()?"hardware_fault":d.direct_mask!=7u?"no_rgb":"resuming",true);
}
/* Same capture and save engines as the preview; no SD activity in raster. */
static bool final_request(bool hold)
{
 if(!d.enabled||!f.source_valid||d.load_pending||d.saving||a.save_requested||
    f.requested||f.capturing||f.saving||f.shown_until||a.job==SD_SAVE_NEXT)return false;
 f.notice_until=0u;f.requested=true;f.hold_after=hold;f.state=1u;f.reason="queued";f.filename[0]=0;
 return true;
}
static void final_failed(const char *reason)
{
 analog_stop();f.requested=f.capturing=f.saving=false;f.state=5u;f.reason=reason;
 if(!d.enabled)return;
 demo_restore_source();(void)demo_draw();
 demo_io_begin();bool ok=act_lcd_text_line(1u,"FINAL FAILED - PREVIEW RETAINED",0xffffu);
 if(!demo_io_end(ok))a.lcd=false;
 d.next_scan=platform_ms()+3000u;
}
static bool final_visible(void)
{
 uint32_t pixels=a.width*a.height,visible=0u;
 for(uint32_t i=0u;i<a.bytes;i+=3u)
  if(result_rgb[i]>=16u||result_rgb[i+1u]>=16u||result_rgb[i+2u]>=16u)++visible;
 return visible>=pixels/100u;
}
static void final_tick(void)
{
 if(f.capturing){
  f.capturing=false;
  if(!a.result_valid||!a.raw_valid||!eq(a.last,"frame_ready")||!final_visible()){
   final_failed("capture_failed");return;
  }
  f.frame=a.frame;f.raw_crc=a.raw_crc;f.out_crc=a.out_crc;f.capture_ms=a.elapsed;++f.renders;
  demo_io_begin();
  bool ok=act_lcd_blit_rgb888_scaled(result_rgb,a.width,a.height,APP_WIDTH/a.width);
  if(ok&&!a.cancel)ok=act_lcd_text_line(0u,"FINAL CAPTURE - UNCALIBRATED",0xffffu);
  if(!demo_io_end(ok)){if(d.enabled)final_failed("display_failed");return;}
  a.save_scale=1u;a.save_frame=a.frame;a.save_crc=a.out_crc;
  a.save_width=a.width;a.save_height=a.height;a.save_origin="final_analog";
  a.saved_name[0]=0;a.save_state=1u;a.save_button_count=a.button_count;
  f.state=3u;f.reason="saving";f.saving=true;start(SD_SAVE_NEXT);return;
 }
 if(f.saving){
  f.saving=false;
  if(a.save_state!=2u){final_failed("save_failed");return;}
  memcpy(f.filename,a.saved_name,sizeof(f.filename));++f.saves;f.state=4u;f.reason="saved";
  if(f.hold_after){d.enabled=false;f.hold_after=false;return;}
  f.shown_until=platform_ms()+5000u;return;
 }
 if(!f.requested)return;
 f.requested=false;
 if(!f.source_valid||d.fallback||d.recover_pending||analog_hw_signals()!=9u||analog_hw_fault()){
  final_failed("not_ready");return;
 }
 demo_io_begin();
 bool ok=act_lcd_text_line(0u,"FINAL CAPTURE - KEEP KNOBS STILL",0xffffu);
 if(ok&&!a.cancel)ok=act_lcd_text_line(1u,f.width==160u?"160 X 120 - THEN SAVE TO SD":"80 X 60 - THEN SAVE TO SD",0xffffu);
 if(ok&&!a.cancel){memcpy(source,final_source,f.width*f.height*3u);a.width=f.width;a.height=f.height;complete_source();}
 if(!demo_io_end(ok)){if(d.enabled)final_failed("cancelled");return;}
 char reply[APP_REPLY];char *clear[]={"ANALOG_CAL_CLEAR"};
 if(!control_snapshot()){final_failed("brightness_busy");return;}
 char noise_arg[2]={(char)('0'+control.active_noise),0};
 char *arm[]={"ANALOG_ARM","effects","3300",control.active_bypass?"1":"0","12","IDC_VERIFIED",noise_arg};
 if(!analog_command(clear,1u,reply,sizeof(reply),false)||reply[0]!='O'||
    !analog_command(arm,7u,reply,sizeof(reply),false)||reply[0]!='O'){
  final_failed("arm_failed");return;
 }
 f.capturing=true;f.state=2u;f.reason="capturing";
 char *capture[]={"PROCESS","external"};app_command(capture,2u,reply);
 if(reply[0]!='O'&&d.enabled)final_failed("capture_failed");
}
static void demo_tick(uint32_t now)
{
 if(!d.enabled)return;
 if(f.capturing||f.saving){final_tick();return;}
 if(f.shown_until){
  if(!demo_due(now,f.shown_until))return;
  f.shown_until=0u;demo_restore_source();(void)demo_draw();d.next_scan=platform_ms();return;
 }
 if(d.awaiting_capture){
  d.awaiting_capture=false;
  if(a.result_valid&&eq(a.last,"frame_ready")&&demo_visible(result_rgb)){
   memcpy(demo_good,result_rgb,d.bytes);d.good_crc=a.out_crc;d.good_frame=a.frame;d.good_analog=true;
   control.good_bypass=control.active_bypass;control.good_noise=control.active_noise;control.good_brightness=control.active_brightness;
   ++d.successes;d.fallback=false;d.reason="live";
   if(d.held_rows)(void)demo_draw();
   d.next_scan=platform_ms();
  }else{
   ++d.failures;if(a.result_valid&&!d.any)++d.blank_frames;
   if(a.result_valid&&d.any)++d.dark_frames;
   if(demo_due(now,d.next_recovery)){d.recover_pending=true;d.recovery_stage=0u;}
   if(analog_hw_fault()==2u)d.ready_seen=false;
   demo_fallback(analog_hw_fault()?"hardware_fault":d.any?"weak_rgb":"no_rgb",true);
   d.next_scan=platform_ms()+2000u;
  }
  return;
 }
 if(d.saving){
  d.saving=false;
  if(a.save_state==1u){a.save_state=3u;a.note_until=now+5000u;}
  if(d.fallback)(void)demo_draw();
  d.next_scan=platform_ms();return;
 }
 if(!a.ui||!a.lcd){
  if(!demo_due(now,d.next_ui))return;
  demo_io_begin();a.ui=platform_ui_arm();
  bool ok=a.ui&&act_lcd_init();a.lcd=demo_io_end(ok);
  d.next_ui=platform_ms()+2000u;
  if(a.lcd)(void)demo_draw();
  return;
 }
 if(a.save_requested){
  /* Save exactly the retained complete displayed image. This can be a
     labeled fallback, not a new ADC frame; DEMO_STATUS exposes provenance. */
  a.width=d.width;a.height=d.height;a.save_scale=1u;
  a.save_frame=d.good_frame;a.save_crc=d.good_crc;a.save_width=d.width;a.save_height=d.height;
  a.save_origin=d.fallback?(d.good_analog?"last_good_analog":"saved_or_source_preview"):"live_capture";
  a.saved_name[0]=0;a.save_state=1u;a.save_requested=false;a.save_button_count=a.button_count;
  d.saving=true;start(SD_SAVE_NEXT);return;
 }
 if(f.requested){final_tick();return;}
 if(d.load_pending||demo_due(now,d.next_card)){demo_media();return;}
 unsigned pins=analog_hw_signals();uint32_t fault=analog_hw_fault();
 if(!(pins&1u)){
  d.ready_seen=false;demo_fallback("waiting_ready",false);return;
 }
 if(pins!=9u){d.ready_seen=false;demo_fallback("control_idle",false);return;}
 if(fault&&fault!=2u){demo_fallback("hardware_fault",false);return;}
 if(!d.ready_seen){d.ready_seen=true;d.ready_since=now;return;}
 if((uint32_t)(now-d.ready_since)<500u)return;
 if(d.recover_pending){demo_recover(now);return;}
 if(!demo_due(now,d.next_scan))return;
 char reply[APP_REPLY];char *clear[]={"ANALOG_CAL_CLEAR"};
 a.cancel=false;
 if(!analog_command(clear,1u,reply,sizeof(reply),false)||reply[0]!='O'){demo_fallback("hardware_fault",false);return;}
 if(!control_snapshot()){demo_fallback("hardware_fault",false);return;}
 char noise_arg[2]={(char)('0'+control.active_noise),0};
 char *arm[]={"ANALOG_ARM","effects","3300",control.active_bypass?"1":"0","12","IDC_VERIFIED",noise_arg}; /* experimental physical blur sampling */
 if(!analog_command(arm,7u,reply,sizeof(reply),false)||reply[0]!='O'){demo_fallback("hardware_fault",false);return;}
 d.any=d.held_rows=false;d.awaiting_capture=true;
 char *scan[]={"PROCESS","scan"};app_command(scan,2u,reply);
 if(reply[0]!='O'){app_stop();a.last="effects_init_failed";}
}
