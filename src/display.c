#include "act_target.h"
#include "act_board_internal.h"
#include "act_core.h"
#include "app.h"

#define ILI9341_SWRESET 0x01u
#define ILI9341_SLPOUT 0x11u
#define ILI9341_DISPON 0x29u
#define ILI9341_CASET 0x2au
#define ILI9341_PASET 0x2bu
#define ILI9341_RAMWR 0x2cu
#define ILI9341_MADCTL 0x36u
#define ILI9341_PIXFMT 0x3au

static bool lcd_reset_wait(uint32_t ticks)
{
 /* Interrupts stay enabled. Recheck the qualified rail, authorization and
    STOP between short waits instead of hiding a long startup interval. */
 for (;;) {
  if (!app_ui_allowed() || app_cancelled()) {
   act_ui_force_safe();return false;
  }
  if (!ticks) return true;
  uint32_t chunk=ticks>1000u?1000u:ticks;
  act_delay_us(chunk);ticks-=chunk;
 }
}

static bool lcd_command(uint8_t command, const uint8_t *data, size_t length)
{
 bool ok;
 act_lcd_select(true);
 act_lcd_data_mode(false);
 ok = act_ui_transfer(&command, 0, 1u, ACT_UI_SPI_LCD);
 if (ok && length != 0u) {
  act_lcd_data_mode(true);
  ok = act_ui_transfer(data, 0, length, ACT_UI_SPI_LCD);
 }
 act_lcd_select(false);
 return ok;
}

static bool lcd_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
 uint8_t column[4] = {
  (uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1
 };
 uint8_t page[4] = {
  (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1
 };
 return lcd_command(ILI9341_CASET, column, sizeof(column)) &&
        lcd_command(ILI9341_PASET, page, sizeof(page));
}

bool act_lcd_init(void)
{
 static const uint8_t power_a[] = {0x39u, 0x2cu, 0x00u, 0x34u, 0x02u};
 static const uint8_t power_b[] = {0x00u, 0xc1u, 0x30u};
 static const uint8_t power_on[] = {0x64u, 0x03u, 0x12u, 0x81u};
 static const uint8_t timing_a[] = {0x85u, 0x00u, 0x78u};
 static const uint8_t timing_b[] = {0x00u, 0x00u};
 static const uint8_t pump[] = {0x20u};
 static const uint8_t initial[] = {0x03u, 0x80u, 0x02u};
 static const uint8_t pwr1[] = {0x23u};
 static const uint8_t pwr2[] = {0x10u};
 static const uint8_t vcom1[] = {0x3eu, 0x28u};
 static const uint8_t vcom2[] = {0x86u};
 static const uint8_t madctl[] = {0x28u};
 static const uint8_t pixfmt[] = {0x55u};
 static const uint8_t frame[] = {0x00u, 0x18u};
 static const uint8_t display[] = {0x08u, 0x82u, 0x27u};
 static const uint8_t gamma_on[] = {0x01u};
 static const uint8_t gamma_curve[] = {0x01u};
 static const uint8_t gamma_pos[] = {
  0x0fu, 0x31u, 0x2bu, 0x0cu, 0x0eu, 0x08u, 0x4eu, 0xf1u,
  0x37u, 0x07u, 0x10u, 0x03u, 0x0eu, 0x09u, 0x00u
 };
 static const uint8_t gamma_neg[] = {
  0x00u, 0x0eu, 0x14u, 0x03u, 0x11u, 0x07u, 0x31u, 0xc1u,
  0x48u, 0x08u, 0x0fu, 0x0cu, 0x31u, 0x36u, 0x0fu
 };

 /* Drive the control pins before reset and before selecting any command. */
 if (!act_ui_bus_enable()) return false;
 act_lcd_reset(false);
 /* The module APX803 can hold RESET low for280ms after its own threshold.
    300000 phase-safe TIM5 ticks give >=327.27ms at the fastest admitted HSI,
    without crediting prior PG/gesture delays. Received APX threshold must
    precede UI_VALID and its0..85C timeout fixture must apply. */
 if (!lcd_reset_wait(300000u)) return false;
 act_lcd_reset(true);
 /* ILI9341 requires120ms from actual RESX release before Sleep Out, not
    merely from an MCU write which an asserting module APX can override. */
 if (!lcd_reset_wait(120000u)) return false;
 if (!lcd_command(ILI9341_SWRESET, 0, 0u)) return false;
 /* ILI9341 SWRESET issued from Sleep Out requires120ms before SLPOUT.
    Measure this interval from the command even on powered reinitialization;
    the preceding hardware RESET wait is a separate requirement. */
 if (!lcd_reset_wait(120000u)) return false;
 if (!lcd_command(0xefu, initial, sizeof(initial)) ||
     !lcd_command(0xcbu, power_a, sizeof(power_a)) ||
     !lcd_command(0xcfu, power_b, sizeof(power_b)) ||
     !lcd_command(0xe8u, timing_a, sizeof(timing_a)) ||
     !lcd_command(0xeau, timing_b, sizeof(timing_b)) ||
     !lcd_command(0xedu, power_on, sizeof(power_on)) ||
     !lcd_command(0xf7u, pump, sizeof(pump)) ||
     !lcd_command(0xc0u, pwr1, sizeof(pwr1)) ||
     !lcd_command(0xc1u, pwr2, sizeof(pwr2)) ||
     !lcd_command(0xc5u, vcom1, sizeof(vcom1)) ||
     !lcd_command(0xc7u, vcom2, sizeof(vcom2)) ||
     !lcd_command(ILI9341_MADCTL, madctl, sizeof(madctl)) ||
     !lcd_command(ILI9341_PIXFMT, pixfmt, sizeof(pixfmt)) ||
     !lcd_command(0xb1u, frame, sizeof(frame)) ||
     !lcd_command(0xb6u, display, sizeof(display)) ||
     !lcd_command(0xf2u, gamma_on, sizeof(gamma_on)) ||
     !lcd_command(0x26u, gamma_curve, sizeof(gamma_curve)) ||
     !lcd_command(0xe0u, gamma_pos, sizeof(gamma_pos)) ||
     !lcd_command(0xe1u, gamma_neg, sizeof(gamma_neg)) ||
     !lcd_command(ILI9341_SLPOUT, 0, 0u)) return false;
 if (!lcd_reset_wait(120000u)) return false;
 if (!lcd_command(ILI9341_DISPON, 0, 0u)) return false;
 if (!lcd_reset_wait(20000u)) return false;
 return true;
}

bool act_lcd_fill(uint16_t rgb565)
{
 uint8_t line[ACT_FRAME_WIDTH * 2u];
 for (size_t i = 0; i < ACT_FRAME_WIDTH; ++i) {
  line[i * 2u] = (uint8_t)(rgb565 >> 8);
  line[i * 2u + 1u] = (uint8_t)rgb565;
 }
 if (!lcd_window(0u, 0u, ACT_FRAME_WIDTH - 1u, ACT_FRAME_HEIGHT - 1u))
  return false;
 uint8_t command = ILI9341_RAMWR;
 act_lcd_select(true);
 act_lcd_data_mode(false);
 bool ok = act_ui_transfer(&command, 0, 1u, ACT_UI_SPI_LCD);
 act_lcd_data_mode(true);
 for (uint32_t row = 0; ok && row < ACT_FRAME_HEIGHT; ++row)
  ok = act_ui_transfer(line, 0, sizeof(line), ACT_UI_SPI_LCD);
 act_lcd_select(false);
 return ok;
}

bool act_lcd_test_bars(void)
{
 static const uint16_t colors[8]={0xffffu,0xffe0u,0x07ffu,0x07e0u,0xf81fu,0xf800u,0x001fu,0u};
 uint8_t line[ACT_FRAME_WIDTH*2u];
 for(unsigned x=0;x<ACT_FRAME_WIDTH;++x){uint16_t c=colors[x*8u/ACT_FRAME_WIDTH];line[x*2u]=(uint8_t)(c>>8u);line[x*2u+1u]=(uint8_t)c;}
 if(!lcd_window(0,0,ACT_FRAME_WIDTH-1u,ACT_FRAME_HEIGHT-1u))return false;
 uint8_t command=ILI9341_RAMWR;act_lcd_select(true);act_lcd_data_mode(false);
 bool ok=act_ui_transfer(&command,0,1u,ACT_UI_SPI_LCD);act_lcd_data_mode(true);
 for(unsigned y=0;ok&&y<ACT_FRAME_HEIGHT;++y)ok=act_ui_transfer(line,0,sizeof(line),ACT_UI_SPI_LCD);
 act_lcd_select(false);return ok;
}

static bool lcd_blit(const uint8_t *rgb,const uint16_t *raw, uint32_t width, uint32_t height,
                     const act_adc_calibration *calibration,uint32_t scale,uint32_t first,uint32_t rows)
{
 if ((scale!=1u&&scale!=2u&&scale!=4u&&scale!=8u)||(!rgb&&!raw) || width == 0u || width > ACT_FRAME_WIDTH/scale ||
     height == 0u || height > ACT_FRAME_HEIGHT/scale || first>=height || !rows || rows>height-first) return false;
 uint8_t line[ACT_FRAME_WIDTH * 2u];
 if(raw&&!calibration)return false;
 if (!lcd_window(0u, (uint16_t)(first*scale), (uint16_t)(width*scale - 1u),
                 (uint16_t)((first+rows)*scale - 1u))) return false;
 uint8_t command = ILI9341_RAMWR;
 act_lcd_select(true);
 act_lcd_data_mode(false);
 bool ok = act_ui_transfer(&command, 0, 1u, ACT_UI_SPI_LCD);
 act_lcd_data_mode(true);
 /* Convert each acquired source pixel once. Repeated enlarged rows reuse
    this one-row buffer; no previous-frame cache or smoothing is introduced. */
 for (uint32_t y = first; ok && y < first+rows; ++y) {
  if(!app_ui_allowed()||app_cancelled()){ok=false;break;}
  for (uint32_t x = 0; x < width; ++x) {
   size_t i=((size_t)y*width+x)*3u;
   uint16_t packed = raw?act_rgb565(act_adc_to_rgb_calibrated(calibration,0u,raw[i]),
      act_adc_to_rgb_calibrated(calibration,1u,raw[i+1u]),
      act_adc_to_rgb_calibrated(calibration,2u,raw[i+2u])):
      act_rgb565(rgb[i],rgb[i+1u],rgb[i+2u]);
   for(uint32_t repeat=0;repeat<scale;++repeat){
    size_t offset=((size_t)x*scale+repeat)*2u;
    line[offset]=(uint8_t)(packed>>8);
    line[offset+1u]=(uint8_t)packed;
   }
  }
  for(uint32_t repeat=0;ok&&repeat<scale;++repeat){
   if(!app_ui_allowed()||app_cancelled()){ok=false;break;}
   ok=act_ui_transfer(line,0,(size_t)width*scale*2u,ACT_UI_SPI_LCD);
  }
 }
 act_lcd_select(false);
 return ok;
}

bool act_lcd_blit_rgb888(const uint8_t *rgb,uint32_t w,uint32_t h)
{return lcd_blit(rgb,0,w,h,0,1u,0u,h);}
bool act_lcd_blit_rgb888_scaled(const uint8_t *rgb,uint32_t w,uint32_t h,uint32_t scale)
{return lcd_blit(rgb,0,w,h,0,scale,0u,h);}
bool act_lcd_blit_rgb888_2x(const uint8_t *rgb,uint32_t w,uint32_t h)
{return lcd_blit(rgb,0,w,h,0,2u,0u,h);}
bool act_lcd_blit_rgb888_rows(const uint8_t *rgb,uint32_t w,uint32_t h,uint32_t scale,uint32_t first,uint32_t rows)
{return lcd_blit(rgb,0,w,h,0,scale,first,rows);}
bool act_lcd_blit_capture(const uint16_t *raw,const act_capture_identity *identity)
{
 uint8_t record[ACT_CAPTURE_RECORD_BYTES];
 if(!raw||!act_capture_encode(identity,record))return false;
 return lcd_blit(0,raw,identity->width,identity->height,&identity->calibration,1u,0u,identity->height);
}

static uint8_t glyph_column(char c,unsigned column)
{
 static const uint8_t digits[10][5]={
  {0x3e,0x51,0x49,0x45,0x3e},{0,0x42,0x7f,0x40,0},
  {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4b,0x31},
  {0x18,0x14,0x12,0x7f,0x10},{0x27,0x45,0x45,0x45,0x39},
  {0x3c,0x4a,0x49,0x49,0x30},{1,0x71,9,5,3},
  {0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1e}
 };
 static const uint8_t letters[26][5]={
  {0x7e,0x11,0x11,0x11,0x7e},{0x7f,0x49,0x49,0x49,0x36},
  {0x3e,0x41,0x41,0x41,0x22},{0x7f,0x41,0x41,0x22,0x1c},
  {0x7f,0x49,0x49,0x49,0x41},{0x7f,9,9,9,1},
  {0x3e,0x41,0x49,0x49,0x7a},{0x7f,8,8,8,0x7f},
  {0,0x41,0x7f,0x41,0},{0x20,0x40,0x41,0x3f,1},
  {0x7f,8,0x14,0x22,0x41},{0x7f,0x40,0x40,0x40,0x40},
  {0x7f,2,0x0c,2,0x7f},{0x7f,4,8,0x10,0x7f},
  {0x3e,0x41,0x41,0x41,0x3e},{0x7f,9,9,9,6},
  {0x3e,0x41,0x51,0x21,0x5e},{0x7f,9,0x19,0x29,0x46},
  {0x46,0x49,0x49,0x49,0x31},{1,1,0x7f,1,1},
  {0x3f,0x40,0x40,0x40,0x3f},{0x1f,0x20,0x40,0x20,0x1f},
  {0x3f,0x40,0x38,0x40,0x3f},{0x63,0x14,8,0x14,0x63},
  {7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43}
 };
 if(column>=5u)return 0u;
 if(c>='a'&&c<='z')c=(char)(c-'a'+'A');
 if(c>='0'&&c<='9')return digits[(unsigned)(c-'0')][column];
 if(c>='A'&&c<='Z')return letters[(unsigned)(c-'A')][column];
 switch(c){
 case ' ':return 0u;
 case '-':return 8u;
 case '.':return column==2u?0x60u:0u;
 case ':':return column==2u?0x36u:0u;
 case '/':return (uint8_t)(0x40u>>column);
 case '_':return 0x40u;
 default:return column==2u?0x51u:column==3u?9u:column==4u?6u:2u;
 }
}

bool act_lcd_text_line(unsigned row,const char *text,uint16_t color)
{
 if(!text||row>=ACT_FRAME_HEIGHT/8u||!app_ui_allowed())
  return false;
 unsigned length=0u;
 while(length<ACT_FRAME_WIDTH/6u&&text[length])++length;
 uint8_t line[ACT_FRAME_WIDTH*2u];
 if(!lcd_window(0u,(uint16_t)(row*8u),ACT_FRAME_WIDTH-1u,(uint16_t)(row*8u+7u)))
  return false;
 uint8_t command=ILI9341_RAMWR;
 act_lcd_select(true);act_lcd_data_mode(false);
 bool ok=act_ui_transfer(&command,0,1u,ACT_UI_SPI_LCD);
 act_lcd_data_mode(true);
 for(unsigned y=0u;ok&&y<8u;++y){
  for(unsigned x=0u;x<ACT_FRAME_WIDTH;++x){
   unsigned index=x/6u;
   uint16_t pixel=index<length&&(glyph_column(text[index],x%6u)&(1u<<y))?color:0u;
   line[x*2u]=(uint8_t)(pixel>>8);line[x*2u+1u]=(uint8_t)pixel;
  }
  ok=act_ui_transfer(line,0,sizeof(line),ACT_UI_SPI_LCD);
 }
 act_lcd_select(false);return ok;
}

