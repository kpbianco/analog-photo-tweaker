#include "act_target.h"
#include "act_board_internal.h"
#include "act_core.h"
#include "diskio.h"
#include "ff.h"

#define SD_CMD0 0u
#define SD_CMD1 1u
#define SD_CMD8 8u
#define SD_CMD9 9u
#define SD_CMD16 16u
#define SD_CMD17 17u
#define SD_CMD24 24u
#define SD_CMD55 55u
#define SD_CMD58 58u
#define SD_ACMD41 (0x80u + 41u)
#define SD_TOKEN_DATA 0xfeu
#define SD_TYPE_BLOCK 0x04u
#define SD_TIMEOUT_US 500000u

static volatile DSTATUS sd_status = STA_NOINIT;
static uint8_t sd_type;
static volatile bool sd_transport_failed;
static FATFS filesystem;

static uint8_t bmp_row[ACT_FRAME_WIDTH*3u];

static bool deadline_reached(uint32_t deadline)
{
 return (int32_t)(act_time_us() - deadline) >= 0;
}

void act_storage_invalidate(void)
{
 /* IRQ-safe publication only. The interrupted foreground observes this
    latch before its next byte; only explicit initialization may clear it. */
 sd_transport_failed=true;sd_status|=STA_NOINIT;
}

static void sd_invalidate(void)
{
 act_storage_invalidate();sd_type=0u;(void)act_sd_select(false);
}

static bool sd_transfer(const uint8_t *tx,uint8_t *rx,size_t length,
                         act_ui_spi_divider speed)
{
 if(sd_transport_failed)return false;
 if(act_ui_transfer(tx,rx,length,speed)&&!sd_transport_failed)return true;
 /* A rejected/unfinished transfer has no claimed byte alignment. Do not
    clock or retry that session until a fresh initialization is requested. */
 sd_invalidate();return false;
}

static bool spi_byte(uint8_t output, uint8_t *input, act_ui_spi_divider speed)
{
 uint8_t received = 0xffu;
 if (!sd_transfer(&output, &received, 1u, speed)) return false;
 if (input) *input = received;
 return true;
}

static bool sd_deselect(void)
{
 uint8_t ignored;
 (void)act_sd_select(false);
 return spi_byte(0xffu,&ignored,ACT_UI_SPI_INIT);
}

static bool sd_wait_ready(act_ui_spi_divider speed)
{
 uint32_t deadline = act_time_us() + SD_TIMEOUT_US;
 uint8_t value = 0u;
 do {
  if (!spi_byte(0xffu, &value, speed)) return false;
  if (value == 0xffu) return true;
 } while (!deadline_reached(deadline));
 return false;
}

static bool sd_select_card(act_ui_spi_divider speed)
{
 if(sd_transport_failed)return false;
 if(!act_sd_select(true)){sd_invalidate();return false;}
 if (sd_wait_ready(speed)) return true;
 sd_deselect();
 return false;
}

static uint8_t sd_command(uint8_t command, uint32_t argument,
                          act_ui_spi_divider speed)
{
 if ((command & 0x80u) != 0u) {
  command &= 0x7fu;
  uint8_t response = sd_command(SD_CMD55, 0u, speed);
  if (response > 1u) return response;
 }

 if(!sd_deselect()||!sd_select_card(speed))return 0xffu;
 uint8_t packet[6] = {
  (uint8_t)(0x40u | command),
  (uint8_t)(argument >> 24),
  (uint8_t)(argument >> 16),
  (uint8_t)(argument >> 8),
  (uint8_t)argument,
  0x01u
 };
 if (command == SD_CMD0) packet[5] = 0x95u;
 if (command == SD_CMD8) packet[5] = 0x87u;
 if (!sd_transfer(packet, 0, sizeof(packet), speed)) return 0xffu;

 uint8_t response = 0xffu;
 for (unsigned attempt = 0; attempt < 10u; ++attempt) {
  if (!spi_byte(0xffu, &response, speed)) return 0xffu;
  if ((response & 0x80u) == 0u) break;
 }
 return response;
}

static bool sd_receive_block(uint8_t *buffer, uint32_t length,
                             act_ui_spi_divider speed)
{
 uint32_t deadline = act_time_us() + SD_TIMEOUT_US;
 uint8_t token = 0xffu;
 do {
  if (!spi_byte(0xffu, &token, speed)) return false;
  if (token == SD_TOKEN_DATA) break;
 } while (!deadline_reached(deadline));
 if (token != SD_TOKEN_DATA) return false;
 if (!sd_transfer(0, buffer, length, speed)) return false;
 uint8_t ignored;
 return spi_byte(0xffu, &ignored, speed) &&
        spi_byte(0xffu, &ignored, speed);
}

static bool sd_send_block(const uint8_t *buffer, uint8_t token)
{
 if (!sd_wait_ready(ACT_UI_SPI_RUN)) return false;
 uint8_t response;
 if (!spi_byte(token, &response, ACT_UI_SPI_RUN)) return false;
 if (!sd_transfer(buffer, 0, 512u, ACT_UI_SPI_RUN)) return false;
 if (!spi_byte(0xffu, &response, ACT_UI_SPI_RUN) ||
     !spi_byte(0xffu, &response, ACT_UI_SPI_RUN) ||
     !spi_byte(0xffu, &response, ACT_UI_SPI_RUN)) return false;
 if ((response & 0x1fu) != 0x05u) return false;
 return sd_wait_ready(ACT_UI_SPI_RUN);
}

DSTATUS disk_initialize(BYTE drive)
{
 if (drive != 0u) return STA_NOINIT;
 sd_status = STA_NOINIT;
 sd_type = 0u;
 sd_transport_failed=false;
 (void)act_sd_select(false);
 uint8_t ignored;
 for (unsigned i = 0; i < 12u; ++i)
  if (!spi_byte(0xffu, &ignored, ACT_UI_SPI_INIT)) return sd_status;

 if (sd_command(SD_CMD0, 0u, ACT_UI_SPI_INIT) == 1u) {
  uint32_t deadline = act_time_us() + 1000000u;
  if (sd_command(SD_CMD8, 0x1aau, ACT_UI_SPI_INIT) == 1u) {
   uint8_t r7[4];
   if (!sd_transfer(0, r7, sizeof(r7), ACT_UI_SPI_INIT) ||
       r7[2] != 0x01u || r7[3] != 0xaau) goto done;
   while (!sd_transport_failed&&!deadline_reached(deadline) &&
          sd_command(SD_ACMD41, 1UL << 30, ACT_UI_SPI_INIT) != 0u) {
   }
   if (sd_transport_failed||deadline_reached(deadline) ||
       sd_command(SD_CMD58, 0u, ACT_UI_SPI_INIT) != 0u) goto done;
   uint8_t ocr[4];
   if (!sd_transfer(0, ocr, sizeof(ocr), ACT_UI_SPI_INIT)) goto done;
   sd_type = (ocr[0] & 0x40u) != 0u ? SD_TYPE_BLOCK : 0x02u;
  } else {
   uint8_t init_command = SD_ACMD41;
   if (sd_command(SD_ACMD41, 0u, ACT_UI_SPI_INIT) > 1u)
    init_command = SD_CMD1;
   while (!sd_transport_failed&&!deadline_reached(deadline) &&
          sd_command(init_command, 0u, ACT_UI_SPI_INIT) != 0u) {
   }
   if (sd_transport_failed||deadline_reached(deadline)) goto done;
   sd_type = init_command == SD_ACMD41 ? 0x02u : 0x01u;
  }
  if ((sd_type & SD_TYPE_BLOCK) == 0u &&
      sd_command(SD_CMD16, 512u, ACT_UI_SPI_INIT) != 0u) sd_type = 0u;
 }

done:
 sd_deselect();
 if(!sd_transport_failed&&sd_type!=0u)sd_status&=(DSTATUS)~STA_NOINIT;
 return sd_transport_failed?STA_NOINIT:sd_status;
}

DSTATUS disk_status(BYTE drive)
{
 return drive==0u&&!sd_transport_failed?sd_status:STA_NOINIT;
}

DRESULT disk_read(BYTE drive, BYTE *buffer, DWORD sector, UINT count)
{
 if (drive != 0u || !buffer || count == 0u || ((sd_status & STA_NOINIT) != 0u||sd_transport_failed))
  return RES_PARERR;
 for (UINT i = 0; i < count; ++i) {
  uint32_t address = (sd_type & SD_TYPE_BLOCK) != 0u ?
                     (uint32_t)(sector + i) : (uint32_t)(sector + i) * 512u;
  if (sd_command(SD_CMD17, address, ACT_UI_SPI_RUN) != 0u ||
      !sd_receive_block(&buffer[(size_t)i * 512u], 512u,
                        ACT_UI_SPI_RUN)) {
   sd_deselect();
   return RES_ERROR;
  }
  if(!sd_deselect())return RES_ERROR;
 }
 return RES_OK;
}

#if _FS_READONLY == 0
DRESULT disk_write(BYTE drive, const BYTE *buffer, DWORD sector, UINT count)
{
 if (drive != 0u || !buffer || count == 0u || ((sd_status & STA_NOINIT) != 0u||sd_transport_failed))
  return RES_PARERR;
 for (UINT i = 0; i < count; ++i) {
  uint32_t address = (sd_type & SD_TYPE_BLOCK) != 0u ?
                     (uint32_t)(sector + i) : (uint32_t)(sector + i) * 512u;
  if (sd_command(SD_CMD24, address, ACT_UI_SPI_RUN) != 0u ||
      !sd_send_block(&buffer[(size_t)i * 512u], SD_TOKEN_DATA)) {
   sd_deselect();
   return RES_ERROR;
  }
  if(!sd_deselect())return RES_ERROR;
 }
 return RES_OK;
}
#endif

DRESULT disk_ioctl(BYTE drive, BYTE command, void *buffer)
{
 if (drive != 0u || ((sd_status & STA_NOINIT) != 0u||sd_transport_failed)) return RES_NOTRDY;
 if (command == CTRL_SYNC) {
  bool ok = sd_select_card(ACT_UI_SPI_RUN);
  bool cleaned=sd_deselect();
  return ok&&cleaned?RES_OK:RES_ERROR;
 }
 if (!buffer) return RES_PARERR;
 if (command == GET_SECTOR_SIZE) {
  *(WORD *)buffer = 512u;
  return RES_OK;
 }
 if (command == GET_BLOCK_SIZE) {
  *(DWORD *)buffer = 1u;
  return RES_OK;
 }
 if (command == GET_SECTOR_COUNT) {
  uint8_t csd[16];
  if (sd_command(SD_CMD9, 0u, ACT_UI_SPI_RUN) != 0u ||
      !sd_receive_block(csd, sizeof(csd), ACT_UI_SPI_RUN)) {
   sd_deselect();
   return RES_ERROR;
  }
  if(!sd_deselect())return RES_ERROR;
  DWORD sectors;
  if ((csd[0] >> 6) == 1u) {
   DWORD csize = ((DWORD)(csd[7] & 0x3fu) << 16) |
                 ((DWORD)csd[8] << 8) | csd[9];
   sectors = (csize + 1u) << 10;
  } else {
   unsigned n = (csd[5] & 15u) + ((csd[10] & 128u) >> 7) +
                ((csd[9] & 3u) << 1) + 2u;
   DWORD csize = ((DWORD)(csd[6] & 3u) << 10) |
                 ((DWORD)csd[7] << 2) | (csd[8] >> 6);
   if (n < 9u || n > 31u) return RES_ERROR;
   sectors = (csize + 1u) << (n - 9u);
  }
  *(DWORD *)buffer = sectors;
  return RES_OK;
 }
 return RES_PARERR;
}

bool act_storage_mount(void)
{
 if(!act_storage_unmount())return false;
 if (disk_initialize(0u) != 0u) return false;
 return f_mount(&filesystem, "", 1u) == FR_OK;
}

bool act_storage_unmount(void)
{
 /* Call only after file handles are closed. Discard old-card filesystem state;
    no SD access occurs while the RAM preview continues. */
 bool ok=f_mount(0,"",0u)==FR_OK;
 sd_invalidate();
 return ok;
}

bool act_storage_list_images(char names[ACT_IMAGE_LIST_CAPACITY][ACT_IMAGE_NAME_BYTES],
 unsigned *count,bool *truncated)
{
 if(!names||!count||!truncated)return false;
 *count=0u;*truncated=false;
 DIR directory;FILINFO info;
 if(f_opendir(&directory,"")!=FR_OK)return false;
 bool ok=true;
 /* Bound CPU/media work even on a pathological directory. Only 8.3 root BMPs
    are admitted by this UI. Truncation is presented, never called complete. */
 unsigned entries=0u;
 for(;entries<256u;++entries){
  if(f_readdir(&directory,&info)!=FR_OK){ok=false;break;}
  if(!info.fname[0])break;
  if(info.fattrib&(AM_DIR|AM_HID|AM_SYS))continue;
  unsigned length=0u;
  while(length<ACT_IMAGE_NAME_BYTES&&info.fname[length])++length;
  if(length<5u||length>=ACT_IMAGE_NAME_BYTES||info.fname[length-4u]!='.'||
     (info.fname[length-3u]!='B'&&info.fname[length-3u]!='b')||
     (info.fname[length-2u]!='M'&&info.fname[length-2u]!='m')||
     (info.fname[length-1u]!='P'&&info.fname[length-1u]!='p'))continue;
  if(*count==ACT_IMAGE_LIST_CAPACITY){*truncated=true;break;}
  for(unsigned i=0u;i<=length;++i)names[*count][i]=info.fname[i];
  ++*count;
 }
 if(entries==256u)*truncated=true;
 if(f_closedir(&directory)!=FR_OK)ok=false;
 if(!ok)*count=0u;
 return ok;
}


static uint32_t read32(const uint8_t *p)
{return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static void write32(uint8_t *p,uint32_t n)
{for(unsigned i=0;i<4u;++i)p[i]=(uint8_t)(n>>(8u*i));}
static bool file_read(FIL *f,void *p,UINT n)
{UINT got=0;return f_read(f,p,n,&got)==FR_OK&&got==n;}
static bool file_write(FIL *f,const void *p,UINT n)
{UINT put=0;return f_write(f,p,n,&put)==FR_OK&&put==n;}

bool act_storage_load_bmp(const char *path,uint8_t *rgb,uint32_t *width,uint32_t *height)
{
 if(!path||!rgb||!width||!height)return false;
 FIL f;uint8_t h[54];bool ok=false;
 if(f_open(&f,path,FA_READ)!=FR_OK)return false;
 if(!file_read(&f,h,54u))goto close;
 uint32_t w=read32(h+18),rh=read32(h+22),off=read32(h+10),size=read32(h+2);
 bool top=(rh&UINT32_C(0x80000000))!=0;
 uint32_t rows=top?(~rh+1u):rh;
 uint32_t stride=(w*3u+3u)&~3u;
 if(h[0]!='B'||h[1]!='M'||read32(h+14)!=40u||h[26]!=1u||h[27]!=0u||
    h[28]!=24u||h[29]!=0u||read32(h+30)!=0u||
    !w||w>320u||!rows||rows>240u||off<54u||
    size>f_size(&f)||(uint64_t)off+(uint64_t)stride*rows>size)goto close;
 for(uint32_t y=0;y<rows;++y){
  uint32_t file_y=top?y:rows-1u-y;
  if(f_lseek(&f,off+file_y*stride)!=FR_OK||
     !file_read(&f,bmp_row,w*3u))goto close;
  for(uint32_t x=0;x<w;++x){
   size_t dst=((size_t)y*w+x)*3u,src=x*3u;
   rgb[dst]=bmp_row[src+2u];rgb[dst+1u]=bmp_row[src+1u];rgb[dst+2u]=bmp_row[src];
  }
 }
 *width=w;*height=rows;ok=true;
close:
 return f_close(&f)==FR_OK&&ok;
}

__attribute__((weak)) bool act_storage_service(void){return true;}
static bool crc_bytes(uint32_t *value,const uint8_t *p,UINT n)
{
 uint32_t crc=*value;
 for(UINT i=0;i<n;++i){
  if((i&31u)==0u&&!act_storage_service())return false;
  crc^=p[i];
  for(unsigned b=0;b<8u;++b)crc=(crc>>1)^((crc&1u)?UINT32_C(0xedb88320):0u);
 }
 *value=crc;return true;
}
static bool write_checked(FIL *f,const uint8_t *p,UINT n,uint32_t *crc)
{
 if(!file_write(f,p,n))return false;
 return crc_bytes(crc,p,n);
}
static bool verify_written(const char *path,uint32_t size,uint32_t expected_crc)
{
 FIL f;if(f_open(&f,path,FA_READ)!=FR_OK)return false;
 bool ok=f_size(&f)==size;uint32_t remaining=size,crc=UINT32_MAX;
 while(ok&&remaining){
  UINT n=remaining>sizeof(bmp_row)?(UINT)sizeof(bmp_row):(UINT)remaining;
  ok=file_read(&f,bmp_row,n);
  if(ok){ok=crc_bytes(&crc,bmp_row,n);remaining-=n;}
 }
 ok=ok&&~crc==expected_crc;
 return f_close(&f)==FR_OK&&ok;
}
static bool save_bmp(const char *path,const uint8_t *rgb,const uint16_t *raw,
                     uint32_t w,uint32_t rows,const act_capture_identity *identity,
                     uint32_t scale,char *next_name)
{
 if((!path&&!next_name)||(!rgb&&!raw)||!w||!rows||
    (scale!=1u&&scale!=2u&&scale!=4u&&scale!=8u)||
    w>320u/scale||rows>240u/scale||(raw&&scale!=1u))return false;
 uint32_t source_width=w;
 w*=scale;rows*=scale;
 uint32_t stride=(w*3u+3u)&~3u;
 uint8_t h[54]={0},padding[3]={0};bool ok=false;FIL f;
 uint32_t crc=UINT32_MAX;
 act_adc_calibration calibration;uint8_t record[ACT_CALIBRATION_RECORD_BYTES],capture_record[ACT_CAPTURE_RECORD_BYTES];
 if(raw){
  if(!identity||identity->width!=w||identity->height!=rows||
     !act_capture_encode(identity,capture_record))return false;
  calibration=identity->calibration;
  if(!act_adc_encode_calibration(&calibration,record))return false;
 }
 h[0]='B';h[1]='M';write32(h+2,54u+stride*rows+(raw?ACT_CALIBRATION_RECORD_BYTES+ACT_CAPTURE_RECORD_BYTES:0u));write32(h+10,54u);
 write32(h+14,40u);write32(h+18,w);write32(h+22,rows);
 h[26]=1u;h[28]=24u;write32(h+34,stride*rows);
 /* Capture saves never silently replace a prior capture. */
 if(next_name){
  next_name[0]=0;bool opened=false;
  for(unsigned version=1u;version<=99u;++version){
   char candidate[13]={'E','D','I','T','E','D',0};unsigned n=6u;
   if(version>=10u)candidate[n++]=(char)('0'+version/10u);
   if(version>=2u)candidate[n++]=(char)('0'+version%10u);
   candidate[n++]='.';candidate[n++]='B';candidate[n++]='M';candidate[n++]='P';candidate[n]=0;
   FRESULT status=f_open(&f,candidate,FA_CREATE_NEW|FA_WRITE);
   if(status==FR_EXIST)continue;
   if(status!=FR_OK)return false;
   for(unsigned i=0u;i<=n;++i)next_name[i]=candidate[i];
   path=next_name;opened=true;break;
  }
  if(!opened)return false;
 }else if(f_open(&f,path,FA_CREATE_NEW|FA_WRITE)!=FR_OK)return false;
 if(!write_checked(&f,h,54u,&crc))goto close;
 for(uint32_t y=0;y<rows;++y){
  for(uint32_t x=0;x<w;++x){
   if((x&31u)==0u&&!act_storage_service())goto close;
   size_t src=((size_t)((rows-1u-y)/scale)*source_width+x/scale)*3u;
   for(unsigned c=0;c<3u;++c)
    bmp_row[x*3u+2u-c]=raw?act_adc_to_rgb_calibrated(&calibration,c,raw[src+c]):rgb[src+c];
  }
  if(!write_checked(&f,bmp_row,w*3u,&crc)||
     !write_checked(&f,padding,stride-w*3u,&crc))goto close;
 }
 /* Metadata follows pixels; bfSize includes it, biSizeImage does not. */
 if(raw&&!write_checked(&f,record,sizeof(record),&crc))goto close;
 if(raw&&!write_checked(&f,capture_record,sizeof(capture_record),&crc))goto close;
 ok=f_sync(&f)==FR_OK;
close:
 if(f_close(&f)!=FR_OK||!ok)return false;
 return verify_written(path,read32(h+2),~crc);
}
bool act_storage_save_bmp(const char *path,const uint8_t *rgb,uint32_t w,uint32_t h)
{return save_bmp(path,rgb,0,w,h,0,1u,0);}
bool act_storage_save_next_bmp(char name[13],const uint8_t *rgb,uint32_t w,uint32_t h,uint32_t scale)
{return name&&save_bmp(0,rgb,0,w,h,0,scale,name);}
bool act_storage_save_capture(const char *path,const uint16_t *raw,const act_capture_identity *identity)
{return raw&&identity&&save_bmp(path,0,raw,identity->width,identity->height,identity,1u,0);}

bool act_storage_load_calibration(const char *path,act_adc_calibration *out)
{
 if(!path||!out)return false;
 FIL f;uint8_t record[ACT_CALIBRATION_RECORD_BYTES];act_adc_calibration candidate;
 if(f_open(&f,path,FA_READ)!=FR_OK)return false;
 bool ok=f_size(&f)==sizeof(record)&&file_read(&f,record,sizeof(record))&&
         act_adc_decode_calibration(record,&candidate)&&candidate.version!=0u;
 if(f_close(&f)!=FR_OK)return false;
 if(!ok)return false;
 *out=candidate;return true;
}
