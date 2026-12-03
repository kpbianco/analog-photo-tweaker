#include "stm32h7xx.h"
#include "analog.h"
#include "effects_pins.h"
#include "app.h"
#include "act_target.h"
#include "grain.h"
static volatile bool live,monitor_ready,running;
static bool fast_spi,row_pending;
static unsigned noise_level;
static volatile uint32_t fault;
static uint32_t began_ms,next_pixel,last_latch,previous_latch;
static analog_timing timing;
void analog_hw_timing(analog_timing *out){*out=timing;}

static void mode(GPIO_TypeDef *p,unsigned pin,uint32_t m)
{
 p->PUPDR&=~(3u<<(pin*2u));p->OSPEEDR&=~(3u<<(pin*2u));p->OTYPER&=~(1u<<pin);
 p->MODER=(p->MODER&~(3u<<(pin*2u)))|(m<<(pin*2u));
}
static void output(GPIO_TypeDef *p,unsigned pin,bool high)
{
 p->BSRR=1u<<(high?pin:pin+16u);mode(p,pin,1u);
#ifdef ANALOG_TRACE_OUTPUT
 ANALOG_TRACE_OUTPUT(p,pin,high);
#endif
}
static void alternate(GPIO_TypeDef *p,unsigned pin){p->AFR[pin/8u]=(p->AFR[pin/8u]&~(15u<<((pin%8u)*4u)))|(5u<<((pin%8u)*4u));mode(p,pin,2u);}
void analog_hw_pull(int lane)
{
 analog_hw_pull_mask(lane>=0&&lane<3?1u<<(unsigned)lane:0u);
}
void analog_hw_pull_mask(unsigned mask)
{
 /* Each pin ALWAYS remains an input, including when pull-up is selected. */
 for(unsigned i=0;i<3u;++i)mode(ADAPTER_PULL_PORT,i+ADAPTER_PULL_FIRST_PIN,0u);
 if(live&&mask<=7u)for(unsigned i=0;i<3u;++i)if(mask&(1u<<i))ADAPTER_PULL_PORT->PUPDR|=1u<<((i+ADAPTER_PULL_FIRST_PIN)*2u);
}
unsigned analog_hw_cache_flags(void){return (SCB->CCR>>16u)&3u;}
unsigned analog_hw_signals(void)
{
 return ((EFFECTS_READY_PORT->IDR>>EFFECTS_READY_PIN)&1u)|
        (((EFFECTS_RUN_PORT->IDR>>EFFECTS_RUN_PIN)&1u)<<1u)|
        (((EFFECTS_BYPASS_PORT->IDR>>EFFECTS_BYPASS_PIN)&1u)<<2u)|
        (((EFFECTS_SYNC_PORT->IDR>>EFFECTS_SYNC_PIN)&1u)<<3u)|
        (((EFFECTS_SCLK_PORT->IDR>>EFFECTS_SCLK_PIN)&1u)<<4u)|
        (((EFFECTS_MOSI_PORT->IDR>>EFFECTS_MOSI_PIN)&1u)<<5u);
}
bool analog_hw_uid_matches(const char *uid)
{
 const volatile uint32_t *words=(const volatile uint32_t *)UID_BASE;const char hex[]="0123456789abcdef";
 for(unsigned i=0;i<24u;++i)if(uid[i]!=hex[(words[i/8u]>>(28u-(i%8u)*4u))&15u])return false;
 return uid[24]==0;
}
bool analog_hw_run(void){return running;}
uint32_t analog_hw_fault(void){return fault;}
void analog_hw_stop(void)
{
 live=false;monitor_ready=false;running=false;
 EFFECTS_RUN_PORT->BSRR=1u<<(EFFECTS_RUN_PIN+16u);
 EFFECTS_BYPASS_PORT->BSRR=1u<<(EFFECTS_BYPASS_PIN+16u); /* bypass selected */
 EFFECTS_SYNC_PORT->BSRR=1u<<EFFECTS_SYNC_PIN;
 analog_hw_pull(-1);
 for(unsigned p=4u;p<=6u;++p)mode(GPIOF,p,3u); /* release meter-only output probes */
 if(RCC->APB2ENR&RCC_APB2ENR_SPI1EN)SPI1->CR1&=~SPI_CR1_SPE;
 output(EFFECTS_SCLK_PORT,EFFECTS_SCLK_PIN,false);output(EFFECTS_MOSI_PORT,EFFECTS_MOSI_PIN,false);output(EFFECTS_SYNC_PORT,EFFECTS_SYNC_PIN,true);
 if(RCC->AHB4ENR&RCC_AHB4ENR_ADC3EN){
  RCC->AHB4RSTR|=RCC_AHB4RSTR_ADC3RST;RCC->AHB4RSTR&=~RCC_AHB4RSTR_ADC3RST;
  RCC->AHB4ENR&=~RCC_AHB4ENR_ADC3EN;
 }
}
static bool abort_fault(uint32_t reason){fault=reason;analog_hw_stop();return false;}
void analog_hw_watchdog(void)
{
 if(live&&(uint32_t)(platform_ms()-began_ms)>30000u)(void)abort_fault(8u);
}
void EXTI15_10_IRQHandler(void)
{
 if(EXTI_D1->PR1&(EFFECTS_READY_MASK)){
  EXTI_D1->PR1=EFFECTS_READY_MASK;
  if(monitor_ready)(void)abort_fault(2u);
 }
}
static bool healthy(void)
{
 if(!live)return false;
 if(monitor_ready&&(!(EFFECTS_READY_PORT->IDR&(EFFECTS_READY_MASK))||(EXTI_D1->PR1&(EFFECTS_READY_MASK))))return abort_fault(2u);
 if(app_cancelled())return abort_fault(9u);
 return true;
}
static bool wait_bits(volatile uint32_t *reg,uint32_t mask,bool set,uint32_t us)
{
 uint32_t start=act_time_us();
 while(((*reg&mask)==mask)!=set){
  if(!healthy())return false;
  if((uint32_t)(act_time_us()-start)>us)return abort_fault(3u);
  platform_poll();
 }
 return healthy();
}
static bool delay(uint32_t ticks)
{
 uint32_t start=act_time_us();
 while((uint32_t)(act_time_us()-start)<ticks){if(!healthy())return false;platform_poll();}
 return healthy();
}
/* Keep short post-latch acquisition waits free of cooperative UI/UART work.
   Interrupts (including READY loss and watchdog) remain enabled. Long waits
   still service transport every 100 nominal us, well within the UART FIFO
   budget at 115200 baud. Never shorten the admitted quiet guard. */
static bool sample_delay(uint32_t ticks)
{
 uint32_t start=act_time_us(),serviced=start;
 for(;;){
  if(!healthy())return false;
  uint32_t now=act_time_us();
  if((uint32_t)(now-start)>=ticks)return healthy();
  if((uint32_t)(now-serviced)>=100u){platform_poll();serviced=act_time_us();}
 }
}
static bool sample_wait_bits(volatile uint32_t *reg,uint32_t mask,bool set,uint32_t us)
{
 uint32_t start=act_time_us(),serviced=start;
 while(((*reg&mask)==mask)!=set){
  if(!healthy())return false;
  uint32_t now=act_time_us();
  if((uint32_t)(now-start)>us)return abort_fault(3u);
  if((uint32_t)(now-serviced)>=100u){platform_poll();serviced=act_time_us();}
 }
 return healthy();
}
bool analog_hw_output_probe_start(unsigned mask)
{
 analog_hw_stop();fault=0u;
 uint32_t rev=DBGMCU->IDCODE>>16u;
 if(mask==0u||mask>7u||(DBGMCU->IDCODE&0xfffu)!=0x450u||
    (rev!=0x2003u&&rev!=0x1003u)||(VREFBUF->CSR&VREFBUF_CSR_ENVR))return abort_fault(1u);
 live=true;began_ms=platform_ms();
 if(!healthy())return false;
 /* ADC3 stays reset/clock-off. Selected PF pins are INPUTS, never outputs.
    Unselected PF pins remain analog; PE stimulus pulls were removed by STOP. */
 for(unsigned c=0;c<3u;++c)if(mask&(1u<<c)){
  mode(GPIOF,c+4u,0u);GPIOF->PUPDR|=1u<<((c+4u)*2u);
 }
 return healthy();
}
/* Configure PLL2 only while ADC3 is stopped. ADC12/UI/system clocks are preserved.
   64MHz /10 *50 /4 =80MHz on both P2 (ADC) and Q2 (SPI1). */
static bool analog_clock_start(void)
{
 if((RCC->CR&(RCC_CR_PLL1ON|RCC_CR_PLL3ON))||(RCC->CFGR&RCC_CFGR_SWS)||
    (RCC->CR&RCC_CR_HSIDIV)||(RCC->AHB1ENR&RCC_AHB1ENR_ADC12EN)||
    (RCC->D1CFGR&(RCC_D1CFGR_D1CPRE|RCC_D1CFGR_HPRE))||
    (RCC->D2CFGR&RCC_D2CFGR_D2PPRE1)||TIM5->PSC!=63u)return abort_fault(5u);
 RCC->CR&=~RCC_CR_PLL2ON;
 if(!wait_bits(&RCC->CR,RCC_CR_PLL2RDY,false,100000u))return false;
 RCC->PLLCKSELR=(RCC->PLLCKSELR&~(RCC_PLLCKSELR_PLLSRC|RCC_PLLCKSELR_DIVM2))|
  RCC_PLLCKSELR_PLLSRC_HSI|(10u<<RCC_PLLCKSELR_DIVM2_Pos);
 RCC->PLLCFGR=(RCC->PLLCFGR&~(RCC_PLLCFGR_PLL2VCOSEL|RCC_PLLCFGR_PLL2RGE|RCC_PLLCFGR_PLL2FRACEN))|
  RCC_PLLCFGR_PLL2RGE_2|RCC_PLLCFGR_DIVQ2EN|RCC_PLLCFGR_DIVP2EN;
 RCC->PLL2DIVR=49u|(3u<<RCC_PLL2DIVR_P2_Pos)|(3u<<RCC_PLL2DIVR_Q2_Pos)|(3u<<RCC_PLL2DIVR_R2_Pos);
 RCC->PLL2FRACR=0u;RCC->CR|=RCC_CR_PLL2ON;
 if(!wait_bits(&RCC->CR,RCC_CR_PLL2RDY,true,100000u))return false;
 RCC->D3CCIPR&=~RCC_D3CCIPR_ADCSEL; /* PLL2P, other peripheral selectors retained */
 return healthy();
}
static bool adc_start(bool reference,bool fast)
{
 analog_hw_stop();fault=0u;
 uint32_t rev=DBGMCU->IDCODE>>16u;
 if((DBGMCU->IDCODE&0xfffu)!=0x450u||(rev!=0x2003u&&rev!=0x1003u)||
    (VREFBUF->CSR&VREFBUF_CSR_ENVR))return abort_fault(1u);
 live=true;began_ms=platform_ms();
 if(!analog_clock_start())return false;
 for(unsigned p=4u;p<=6u;++p)mode(GPIOF,p,3u);
 RCC->AHB4ENR|=RCC_AHB4ENR_ADC3EN;(void)RCC->AHB4ENR;
 RCC->AHB4RSTR|=RCC_AHB4RSTR_ADC3RST;RCC->AHB4RSTR&=~RCC_AHB4RSTR_ADC3RST;
 /* PLL2P80MHz. Passive/reference: V /6 /2, Y /12.
    External: V /2 /2, Y /4 =20MHz. Boost accommodates HSI upper tolerance.
    ST LL ADC boost mapping: V12.5..25MHz=BOOST_1; Y>20MHz=BOOST_0. */
 ADC3_COMMON->CCR=((fast?(rev==0x2003u?1u:2u):(rev==0x2003u?3u:6u))<<ADC_CCR_PRESC_Pos)|(reference?ADC_CCR_VREFEN:0u);
 ADC3->CR&=~ADC_CR_DEEPPWD;ADC3->CR|=ADC_CR_ADVREGEN;
 if(!delay(52u))return false;
 ADC3->CR=(ADC3->CR&~ADC_CR_BOOST)|(fast?(rev==0x2003u?ADC_CR_BOOST_1:ADC_CR_BOOST_0):(rev==0x2003u?ADC_CR_BOOST_0:0u));
 ADC3->DIFSEL=0u;ADC3->CR|=ADC_CR_ADCALLIN|ADC_CR_ADCAL;
 if(!wait_bits(&ADC3->CR,ADC_CR_ADCAL,false,100000u))return false;
 ADC3->CFGR=0u;ADC3->CFGR2=0u;ADC3->PCSEL=(1u<<9u)|(1u<<4u)|(1u<<8u);
 ADC3->SMPR1=(5u<<ADC_SMPR1_SMP9_Pos)|(5u<<ADC_SMPR1_SMP4_Pos)|(5u<<ADC_SMPR1_SMP8_Pos);
 /* VREFINT is internal ADC3 channel19 (RM0433), no GPIO stimulus.
    52us startup above and 810.5 cycles exceed its stabilization/acquisition needs. */
 if(reference){ADC3->PCSEL|=1u<<19u;ADC3->SMPR2=7u<<ADC_SMPR2_SMP19_Pos;}
 ADC3->ISR=ADC_ISR_ADRDY;ADC3->CR|=ADC_CR_ADEN;
 return wait_bits(&ADC3->ISR,ADC_ISR_ADRDY,true,20000u);
}
bool analog_hw_adc_start(void){return adc_start(false,false);}
bool analog_hw_external_adc_start(void){return adc_start(false,true);}
bool analog_hw_reference_start(void){return adc_start(true,false);}
uint16_t analog_hw_reference_cal(void){return *(const volatile uint16_t *)0x1ff1e860u;}
static bool adc_single(unsigned channel,uint16_t *raw)
{
 if(!healthy()||!(RCC->AHB4ENR&RCC_AHB4ENR_ADC3EN))return false;
 ADC3->SQR1=channel<<ADC_SQR1_SQ1_Pos;
 ADC3->ISR=ADC_ISR_EOC|ADC_ISR_EOS|ADC_ISR_OVR;ADC3->CR|=ADC_CR_ADSTART;
 if(!wait_bits(&ADC3->ISR,ADC_ISR_EOC,true,2000u))return false;
 *raw=(uint16_t)ADC3->DR;
 if(ADC3->ISR&ADC_ISR_OVR)return abort_fault(4u);
 return wait_bits(&ADC3->CR,ADC_CR_ADSTART,false,2000u);
}
bool analog_hw_reference_read(uint16_t *raw)
{
 if(!healthy()||!(ADC3_COMMON->CCR&ADC_CCR_VREFEN))return false;
 return adc_single(19u,raw);
}
bool analog_hw_adc_read(uint16_t raw[3])
{
 static const unsigned channels[3]={9u,4u,8u};
 /* Three explicit single conversions avoid sequence overrun without DMA. */
 for(unsigned c=0;c<3u;++c)if(!adc_single(channels[c],&raw[c]))return false;
 return healthy();
}
/* ADC-only short wait: keep hardware fault checks in every poll, but avoid
   repeated application/transport checks on a completed conversion. Full
   cancellation checks occur before each channel and after the three reads;
   stalled waits service the transport and cancellation at least every100us.
   READY and watchdog interrupts remain enabled throughout. */
static inline __attribute__((always_inline)) bool adc_live(void)
{
 if(!live)return false;
 if(monitor_ready&&(!(EFFECTS_READY_PORT->IDR&EFFECTS_READY_MASK)||(EXTI_D1->PR1&EFFECTS_READY_MASK)))return abort_fault(2u);
 return true;
}
static bool adc_wait_eoc(void)
{
 uint32_t start=act_time_us(),serviced=start;
 for(;;){
  if(!adc_live())return false;
  uint32_t status=ADC3->ISR;
  if(status&ADC_ISR_OVR)return abort_fault(4u);
  if(status&ADC_ISR_EOC)return true;
  uint32_t now=act_time_us();
  if((uint32_t)(now-start)>2000u)return abort_fault(3u);
  if((uint32_t)(now-serviced)>=100u){
   platform_poll();serviced=act_time_us();if(!healthy())return false;
  }
 }
}
static bool adc_sample_read(uint16_t raw[3],uint32_t elapsed[3])
{
 static const unsigned channels[3]={9u,4u,8u};
 if(!(RCC->AHB4ENR&RCC_AHB4ENR_ADC3EN))return false;
 for(unsigned c=0;c<3u;++c){
  if(!healthy())return false;
  ADC3->SQR1=channels[c]<<ADC_SQR1_SQ1_Pos;
  ADC3->ISR=ADC_ISR_EOC|ADC_ISR_EOS|ADC_ISR_OVR;ADC3->CR|=ADC_CR_ADSTART;
  if(!adc_wait_eoc())return false;
  raw[c]=(uint16_t)ADC3->DR;
  elapsed[c]=act_time_us()-last_latch;
  if(ADC3->ISR&ADC_ISR_OVR)return abort_fault(4u);
  if((ADC3->CR&ADC_CR_ADSTART)&&!sample_wait_bits(&ADC3->CR,ADC_CR_ADSTART,false,2000u))return false;
 }
 return healthy();
}
static void spi_restore(void)
{
 SPI1->CR1=SPI_CR1_SSI;SPI1->CFG1=31u|((fast_spi?2u:4u)<<SPI_CFG1_MBR_Pos); /* raster /8=10MHz; init /32=2.5MHz */
 SPI1->CFG2=SPI_CFG2_MASTER|SPI_CFG2_SSM|SPI_CFG2_AFCNTR|SPI_CFG2_CPHA|SPI_CFG2_COMM_0;
 SPI1->IFCR=UINT32_MAX;
}
static inline __attribute__((always_inline)) bool fast_guard(uint32_t ticks)
{
 uint32_t start=act_time_us();
 while((uint32_t)(act_time_us()-start)<ticks)if(!adc_live())return false;
 return adc_live();
}
static bool spi_done(uint32_t mask)
{
 uint32_t start=act_time_us(),serviced=start;
 for(;;){
  if(!adc_live())return false;
  uint32_t sr=SPI1->SR;
  if(sr&(SPI_SR_MODF|SPI_SR_OVR|SPI_SR_UDR))return abort_fault(11u);
  if((sr&mask)==mask)return true;
  uint32_t now=act_time_us();
  if((uint32_t)(now-start)>2000u)return abort_fault(3u);
  if((uint32_t)(now-serviced)>=100u){platform_poll();serviced=act_time_us();if(!healthy())return false;}
 }
}
static bool fast_word(uint32_t value)
{
 if(!healthy())return false;
 spi_restore();SPI1->CR2=1u;
 if(!fast_guard(2u))return false;
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(!adc_live()){__set_PRIMASK(irq);return false;}
 SPI1->CR1|=SPI_CR1_SPE;EFFECTS_SYNC_PORT->BSRR=1u<<(EFFECTS_SYNC_PIN+16u);__set_PRIMASK(irq);
 if(!fast_guard(2u)||!spi_done(SPI_SR_TXP))return false;
 irq=__get_PRIMASK();__disable_irq();
 if(!adc_live()){__set_PRIMASK(irq);return false;}
 SPI1->CR1|=SPI_CR1_CSTART;SPI1->TXDR=value;
#ifdef ANALOG_TRACE_WORD
 ANALOG_TRACE_WORD(value);
#endif
 __set_PRIMASK(irq);
 if(!spi_done(SPI_SR_EOT|SPI_SR_TXC)||!fast_guard(2u))return false;
 SPI1->CR1&=~SPI_CR1_SPE;EFFECTS_SYNC_PORT->BSRR=1u<<EFFECTS_SYNC_PIN;
 last_latch=act_time_us();return adc_live();
}
static bool word(uint32_t value)
{
 if(!healthy())return false;
 spi_restore();SPI1->CR2=1u;
 /* EOT+TXC, full 32 bits, separate SPE/CSTART, >=1us SYNC guards. */
 if(!sample_delay(2u))return false;
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(!healthy()){__set_PRIMASK(irq);return false;}
 SPI1->CR1|=SPI_CR1_SPE;EFFECTS_SYNC_PORT->BSRR=1u<<(EFFECTS_SYNC_PIN+16u);
 __set_PRIMASK(irq);
 if(!sample_delay(2u))return false;
 irq=__get_PRIMASK();__disable_irq();
 if(!healthy()){__set_PRIMASK(irq);return false;}
 SPI1->CR1|=SPI_CR1_CSTART;__set_PRIMASK(irq);
 if(!sample_wait_bits(&SPI1->SR,SPI_SR_TXP,true,2000u))return false;
 irq=__get_PRIMASK();__disable_irq();
 if(!healthy()){__set_PRIMASK(irq);return false;}
 SPI1->TXDR=value;
#ifdef ANALOG_TRACE_WORD
 ANALOG_TRACE_WORD(value);
#endif
 __set_PRIMASK(irq);
 if(!sample_wait_bits(&SPI1->SR,SPI_SR_EOT|SPI_SR_TXC,true,2000u)||!sample_delay(2u))return false;
 SPI1->CR1&=~SPI_CR1_SPE;EFFECTS_SYNC_PORT->BSRR=1u<<EFFECTS_SYNC_PIN;
 last_latch=act_time_us(); /* software timestamp after SYNC rising, not scope aperture */
 return healthy();
}
bool analog_hw_effects_start(bool bypass,uint16_t brightness)
{
 if(brightness>4095u)return abort_fault(10u);
 fast_spi=false;row_pending=true;noise_level=0u;
 if(!healthy())return false;
 RCC->APB4ENR|=RCC_APB4ENR_SYSCFGEN;(void)RCC->APB4ENR;
 /* Do not silently rewrite option bytes. Reject an enabled HSLV option. */
 if(FLASH->OPTSR_CUR&FLASH_OPTSR_IO_HSLV)return abort_fault(5u);
 SYSCFG->CCCSR&=~SYSCFG_CCCSR_HSLV;
 mode(EFFECTS_READY_PORT,EFFECTS_READY_PIN,0u);EFFECTS_READY_PORT->PUPDR|=2u<<(EFFECTS_READY_PIN*2u);
 SYSCFG->EXTICR[EFFECTS_READY_PIN/4u]=(SYSCFG->EXTICR[EFFECTS_READY_PIN/4u]&~(15u<<((EFFECTS_READY_PIN%4u)*4u)))|
  (EFFECTS_READY_EXTI_PORT<<((EFFECTS_READY_PIN%4u)*4u));
 EXTI->RTSR1&=~(EFFECTS_READY_MASK);EXTI->FTSR1|=EFFECTS_READY_MASK;
 EXTI_D1->PR1=EFFECTS_READY_MASK;EXTI_D1->IMR1|=EFFECTS_READY_MASK;
 NVIC_SetPriority(EXTI15_10_IRQn,0u);NVIC_EnableIRQ(EXTI15_10_IRQn);
 /* READY must already be high and stay high throughout a 10ms+ guard.
    Supply stability and S1/S2 remain operator attestations, not measurements. */
 if(!(EFFECTS_READY_PORT->IDR&(EFFECTS_READY_MASK)))return abort_fault(2u);
 monitor_ready=true;
 if(!delay(10320u))return false; /* >=10ms at 66MHz HSI upper envelope */
 /* Preserve SPI45SEL: display/SD keep their proven HSI kernel clock. */
 RCC->D2CCIP1R=(RCC->D2CCIP1R&~RCC_D2CCIP1R_SPI123SEL)|RCC_D2CCIP1R_SPI123SEL_0;
 RCC->APB2ENR|=RCC_APB2ENR_SPI1EN;(void)RCC->APB2ENR;
 RCC->APB2RSTR|=RCC_APB2RSTR_SPI1RST;RCC->APB2RSTR&=~RCC_APB2RSTR_SPI1RST;
 uint32_t irq=__get_PRIMASK();__disable_irq();
 if(!healthy()){__set_PRIMASK(irq);return false;}
 spi_restore();alternate(EFFECTS_SCLK_PORT,EFFECTS_SCLK_PIN);alternate(EFFECTS_MOSI_PORT,EFFECTS_MOSI_PIN);
 output(EFFECTS_BYPASS_PORT,EFFECTS_BYPASS_PIN,effects_bypass_level(bypass));output(EFFECTS_RUN_PORT,EFFECTS_RUN_PIN,true);running=true;
 __set_PRIMASK(irq);
 /* TI SBAS430F section8.2.10/table6: reset all DAC registers before
    reference enable. Pixel writes alone do not clear retained power-down or
    update configuration. This needs working SPI; it cannot repair missing SYNC.
    10ms reset guard is conservative, not a datasheet minimum specification. */
 if(!delay(105u)||!word(0x07000000u)||!delay(10320u)||
    !word(0x08000001u)||!delay(10320u))return false;
 /* DAC7568IAPWR, TI SBAS430F tables4/7: 12 data bits at DB19:8.
    Selected brightness D, noise E midpoint; single-channel input writes.
    The unchanged RGB common-update command latches D before row settling.
    D is then steady: no D writes or brightness work in the pixel loop. */
 if(!word(0x00300000u|((uint32_t)brightness<<8u))||!word(0x00480000u))return false;
 fast_spi=true;next_pixel=act_time_us();previous_latch=0u;timing=(analog_timing){0};return true;
}
bool analog_hw_noise(unsigned level)
{
 if(level>3u||!healthy()||!running||timing.pixels)return false;
 noise_level=level;return true;
}
static bool rgb_write(const uint8_t rgb[3])
{
 /* Stage E first; the existing C write/update-all latches E and RGB together.
    Row priming uses the same pixel index as the first recorded pixel. OFF
    retains the baseline three-word path and midpoint initialized at start. */
 if(noise_level&&!fast_word(0x00400000u|((uint32_t)grain_code(timing.pixels,noise_level)<<8u)))return false;
 for(unsigned c=0;c<3u;++c){
  uint32_t code=(4096u*(255u+8u*rgb[c])+1275u)/2550u;
  uint32_t value=((c==2u?2u:0u)<<24u)|(c<<20u)|(code<<8u);
  if(!fast_word(value))return false;
 }
 return true;
}
bool analog_hw_row_begin(const uint8_t rgb[3])
{
 if(!healthy()||!running||!rgb_write(rgb)||!delay(1000u))return false;
 row_pending=true;++timing.rows;next_pixel=act_time_us();return healthy();
}
bool analog_hw_effects_pixel(const uint8_t rgb[3],uint16_t raw[3],uint32_t quiet)
{
 if(!healthy()||!running)return false;
 if(quiet<ANALOG_MIN_QUIET_TICKS||quiet>5000u)return abort_fault(10u);
 uint32_t serviced=act_time_us();
 while((int32_t)(act_time_us()-next_pixel)<0){
  if(!adc_live())return false;
  uint32_t now=act_time_us();
  if((uint32_t)(now-serviced)>=100u){platform_poll();serviced=act_time_us();if(!healthy())return false;}
 }
 uint32_t start=act_time_us();
 if(!rgb_write(rgb))return false;
 uint32_t elapsed[3];
 if(!sample_delay(quiet)||!adc_sample_read(raw,elapsed))return false;
 for(unsigned c=0;c<3u;++c){
  if(!timing.pixels||elapsed[c]<timing.read_min[c])timing.read_min[c]=elapsed[c];
  if(elapsed[c]>timing.read_max[c])timing.read_max[c]=elapsed[c];
 }
 if(timing.pixels){
  uint32_t period=last_latch-previous_latch;
  if(timing.pixels==1u||period<timing.period_min)timing.period_min=period;
  if(period>timing.period_max)timing.period_max=period;
  if(!row_pending){
   if(!timing.within_count||period<timing.within_min)timing.within_min=period;
   if(period>timing.within_max)timing.within_max=period;
   ++timing.within_count;timing.within_sum+=period;
   if(period>=95u&&period<=105u)++timing.near100;
   if(period>=143u&&period<=158u)++timing.near150;
  }
 }
 row_pending=false;previous_latch=last_latch;++timing.pixels;
 next_pixel=start+ANALOG_PERIOD_TICKS;
 if((int32_t)(act_time_us()-next_pixel)>0)next_pixel=act_time_us();
 return healthy();
}
