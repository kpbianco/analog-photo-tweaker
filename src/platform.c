#include "stm32h7xx.h"
#include "app.h"
#include "act_target.h"
#include "act_board_internal.h"
static bool ui_active,analog_active;
static uint32_t hw_fault,loop_fault;
uint32_t platform_loop_fault(void){return loop_fault;}
void act_gpio_write(GPIO_TypeDef *p,unsigned pin,bool high){p->BSRR=1u<<(high?pin:pin+16u);}
static void mode(GPIO_TypeDef *p,unsigned pin,uint32_t m)
{
 p->MODER=(p->MODER&~(3u<<(pin*2u)))|(m<<(pin*2u));
 p->PUPDR&=~(3u<<(pin*2u));p->OTYPER&=~(1u<<pin);p->OSPEEDR&=~(3u<<(pin*2u));
}
static void af(GPIO_TypeDef *p,unsigned pin){p->AFR[pin/8u]=(p->AFR[pin/8u]&~(15u<<((pin%8u)*4u)))|(5u<<((pin%8u)*4u));mode(p,pin,2u);}
#ifndef UI_TIME_READ
#define UI_TIME_READ() (TIM5->CNT)
#endif
uint32_t act_time_us(void){return UI_TIME_READ();}
void act_delay_us(uint32_t us){uint32_t t=act_time_us();while((uint32_t)(act_time_us()-t)<us){platform_poll();}}
void act_record_hw_fault(uint32_t fault){hw_fault=fault;}
static bool wait_reg(volatile uint32_t *r,uint32_t mask,bool set,uint32_t timeout)
{
 uint32_t t=act_time_us();
 while(((*r&mask)!=0u)!=set){if((uint32_t)(act_time_us()-t)>timeout)return false;}
 return true;
}
void platform_loop_stop(void)
{
 if(!analog_active)return;
 DAC1->CR=0u;
 RCC->AHB1RSTR|=RCC_AHB1RSTR_ADC12RST;RCC->AHB1RSTR&=~RCC_AHB1RSTR_ADC12RST;
 RCC->AHB1ENR&=~RCC_AHB1ENR_ADC12EN;
 analog_active=false;
}
bool platform_loop_start(void)
{
 loop_fault=1u;
 uint32_t revision=DBGMCU->IDCODE>>16u;
 if(revision!=0x2003u&&revision!=0x1003u)return false;
 mode(GPIOA,4u,3u); /* PA4 pad shares DAC1_OUT1 and ADC1_INP18, DS12117. */
 RCC->AHB1ENR|=RCC_AHB1ENR_ADC12EN;
 RCC->APB1LENR|=RCC_APB1LENR_DAC12EN;
 (void)RCC->APB1LENR;
 analog_active=true;
 RCC->AHB1RSTR|=RCC_AHB1RSTR_ADC12RST;RCC->AHB1RSTR&=~RCC_AHB1RSTR_ADC12RST;
 RCC->APB1LRSTR|=RCC_APB1LRSTR_DAC12RST;RCC->APB1LRSTR&=~RCC_APB1LRSTR_DAC12RST;
 /* Synchronous HCLK/4: 16 MHz on Y, fixed additional /2 => 8 MHz on V. */
 ADC12_COMMON->CCR=ADC_CCR_CKMODE_0|ADC_CCR_CKMODE_1;
 ADC1->CR&=~ADC_CR_DEEPPWD;ADC1->CR|=ADC_CR_ADVREGEN;
 uint32_t t=act_time_us();while((uint32_t)(act_time_us()-t)<50u){}
 ADC1->CR=(ADC1->CR&~ADC_CR_BOOST)|(revision==0x2003u?ADC_CR_BOOST_0:0u);
 ADC1->DIFSEL=0u;ADC1->CR|=ADC_CR_ADCALLIN|ADC_CR_ADCAL;
 /* ST HAL specifies up to 165010 ADC cycles: 20.63 ms at 8 MHz. */
 loop_fault=2u;
 if(!wait_reg(&ADC1->CR,ADC_CR_ADCAL,false,100000u))goto fail;
 ADC1->CFGR=0u;ADC1->CFGR2=0u;ADC1->PCSEL=1u<<18u;
 ADC1->SMPR2=7u<<ADC_SMPR2_SMP18_Pos; /* 810.5 cycles, intentionally slow. */
 ADC1->SQR1=18u<<ADC_SQR1_SQ1_Pos;
 ADC1->ISR=ADC_ISR_ADRDY;ADC1->CR|=ADC_CR_ADEN;
 loop_fault=3u;
 if(!wait_reg(&ADC1->ISR,ADC_ISR_ADRDY,true,20000u))goto fail;
 DAC1->MCR=0u; /* Normal buffered output to PA4; no external load admitted. */
 DAC1->DHR12R1=512u;DAC1->CR=DAC_CR_EN1;
 t=act_time_us();while((uint32_t)(act_time_us()-t)<100u){}
 loop_fault=0u;return true;
fail: platform_loop_stop();return false;
}
bool platform_loop_sample(uint16_t code,uint16_t *raw)
{
 if(!analog_active||code<512u||code>3583u||app_cancelled())return false;
 DAC1->DHR12R1=code;
 uint32_t t=act_time_us();while((uint32_t)(act_time_us()-t)<50u){}
 ADC1->ISR=ADC_ISR_EOC|ADC_ISR_EOS|ADC_ISR_OVR;
 ADC1->CR|=ADC_CR_ADSTART;
 if(!wait_reg(&ADC1->ISR,ADC_ISR_EOC,true,2000u)){loop_fault=4u;return false;}
 *raw=(uint16_t)ADC1->DR;
 if(ADC1->ISR&ADC_ISR_OVR){loop_fault=5u;return false;}
 return true;
}
bool platform_ui_arm(void)
{
 act_storage_invalidate();
 /* Explicit stock-module power/wiring acknowledgement, no fake UI_VALID pin. */
 act_gpio_write(GPIOE,10u,true);act_gpio_write(GPIOE,11u,false);act_gpio_write(GPIOE,15u,false);
 act_gpio_write(GPIOF,3u,true);act_gpio_write(GPIOE,9u,true); /* Optional touch CS held inactive. */
 mode(GPIOE,10u,1u);mode(GPIOE,11u,1u);mode(GPIOE,15u,1u);mode(GPIOF,3u,1u);mode(GPIOE,9u,1u);
 RCC->D2CCIP1R=(RCC->D2CCIP1R&~RCC_D2CCIP1R_SPI45SEL)|RCC_D2CCIP1R_SPI45SEL_0|RCC_D2CCIP1R_SPI45SEL_1;
 RCC->CR|=RCC_CR_HSIKERON;RCC->APB2ENR|=RCC_APB2ENR_SPI4EN;(void)RCC->APB2ENR;
 RCC->APB2RSTR|=RCC_APB2RSTR_SPI4RST;RCC->APB2RSTR&=~RCC_APB2RSTR_SPI4RST;
 af(GPIOE,12u);af(GPIOE,13u);af(GPIOE,14u);
 SPI4->CR1=SPI_CR1_SSI;SPI4->CFG2=SPI_CFG2_MASTER|SPI_CFG2_SSM|SPI_CFG2_AFCNTR;
 ui_active=true;hw_fault=0u;return true;
}
bool act_ui_bus_enable(void){return ui_active&&app_ui_allowed()&&!app_cancelled();}
void platform_ui_off(void)
{
 if(ui_active){SPI4->CR1&=~SPI_CR1_SPE;act_gpio_write(GPIOE,10u,true);act_gpio_write(GPIOF,3u,true);}
 for(unsigned p=9u;p<=15u;++p)mode(GPIOE,p,0u);
 mode(GPIOF,3u,0u);ui_active=false;act_storage_invalidate();app_ui_lost();
}
void act_ui_force_safe(void){platform_ui_off();}
void act_lcd_select(bool selected){if(ui_active){if(selected)act_gpio_write(GPIOF,3u,true);act_gpio_write(GPIOE,10u,!selected);}}
void act_lcd_data_mode(bool data){if(ui_active)act_gpio_write(GPIOE,11u,data);}
void act_lcd_reset(bool high){if(ui_active)act_gpio_write(GPIOE,15u,high);}
bool act_sd_select(bool selected){if(!ui_active)return !selected;if(selected){act_gpio_write(GPIOE,10u,true);if(app_cancelled())return false;}act_gpio_write(GPIOF,3u,!selected);return true;}
#ifndef UI_WRITE8
#define UI_WRITE8(value) (*(volatile uint8_t *)&SPI4->TXDR=(value))
#define UI_READ8() (*(volatile uint8_t *)&SPI4->RXDR)
#endif
bool act_ui_transfer(const uint8_t *tx,uint8_t *rx,size_t length,act_ui_spi_divider divider)
{
 if(!act_ui_bus_enable()||!length||length>65535u)return false;
 SPI4->CR1&=~SPI_CR1_SPE;SPI4->IFCR=UINT32_MAX;
 /* Local stock-module LCD write path: HSI64 /16 = nominal4MHz.
    SD retains its existing divider. ILI9341 4-wire writes require >=100ns
    clock period; /16 gives >=242ns at the admitted66MHz HSI envelope.
    Preserve GPIO settings, full-duplex receive draining, STOP and timeouts. */
 uint32_t mbr=divider==ACT_UI_SPI_LCD?3u:(uint32_t)divider;
 SPI4->CFG1=(7u<<SPI_CFG1_DSIZE_Pos)|(mbr<<SPI_CFG1_MBR_Pos);
 SPI4->CR2=(uint32_t)length;
 /* RM0433: CSTART may be set only after SPE=1; separate volatile writes. */
 SPI4->CR1=SPI_CR1_SSI|SPI_CR1_SPE;
 SPI4->CR1|=SPI_CR1_CSTART;
 /* RM0433 table415: SPI4 has8-byte RX/TX FIFOs. LCD writes may
    queue at most8 bytes before draining every received byte, so even a
    preemption cannot overflow RX. SD retains its byte-at-a-time path. */
 size_t burst=divider==ACT_UI_SPI_LCD?8u:1u;
 for(size_t i=0;i<length;){
  if((i&7u)==0u){platform_poll();if(app_cancelled())goto fail;}
  size_t count=length-i<burst?length-i:burst;
  for(size_t j=0;j<count;++j){
   if(!wait_reg(&SPI4->SR,SPI_SR_TXP,true,2000u))goto fail;
   UI_WRITE8(tx?tx[i+j]:0xffu);
  }
  for(size_t j=0;j<count;++j){
   if(!wait_reg(&SPI4->SR,SPI_SR_RXP,true,2000u))goto fail;
   uint8_t data=UI_READ8();if(rx)rx[i+j]=data;
  }
  if(SPI4->SR&SPI_SR_OVR)goto fail;
  i+=count;
 }
 if(!wait_reg(&SPI4->SR,SPI_SR_EOT,true,2000u))goto fail;
 SPI4->CR1&=~SPI_CR1_SPE;SPI4->IFCR=UINT32_MAX;return true;
fail:
 SPI4->CR1&=~SPI_CR1_SPE;act_lcd_select(false);(void)act_sd_select(false);
 hw_fault=ACT_HW_UI_TIMEOUT;return false;
}
