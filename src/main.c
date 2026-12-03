#include "stm32h7xx.h"
#include "app.h"
#include "bench_uart.h"
#include "effects_pins.h"
#include "button_gesture.h"
static volatile uint32_t ticks;
static bench_protocol protocol;
static diag_state button;
static button_gesture gesture;
static char identity[160]="fw=nucleo-0.3 build=handoff-portable uid=";
void analog_hw_watchdog(void);
void SysTick_Handler(void){++ticks;analog_hw_watchdog();}
uint32_t platform_ms(void){return ticks;}
void platform_poll(void)
{
 static uint32_t previous=UINT32_MAX;
 bench_uart_service(&protocol,ticks);uint32_t now=ticks;
 if(now!=previous){
  previous=now;uint32_t presses=button.presses;
  diag_step(&button,now,(GPIOC->IDR&(1u<<13u))!=0u);
  unsigned action=button_gesture_step(&gesture,now,button.presses!=presses,button.stable!=0u);
  if(action==1u)app_button();
  if(action==2u)app_button_double();
  if(action==3u)app_button_noise_step();
  if(action==4u)app_button_noise_commit();
  if(action==5u)app_button_triple();
  GPIOB->BSRR=1u<<(((now/500u)&1u)?0u:16u);
  GPIOE->BSRR=1u<<(app_is_busy()?1u:17u);
 }
}
static void output(GPIO_TypeDef *p,unsigned pin,bool high)
{
 p->BSRR=1u<<(high?pin:pin+16u);p->OTYPER&=~(1u<<pin);
 p->PUPDR&=~(3u<<(pin*2u));p->OSPEEDR&=~(3u<<(pin*2u));
 p->MODER=(p->MODER&~(3u<<(pin*2u)))|(1u<<(pin*2u));
}
int main(void)
{
 RCC->AHB4ENR|=RCC_AHB4ENR_GPIOAEN|RCC_AHB4ENR_GPIOBEN|RCC_AHB4ENR_GPIOCEN|
                RCC_AHB4ENR_GPIODEN|RCC_AHB4ENR_GPIOEEN|RCC_AHB4ENR_GPIOFEN;
 RCC->AHB2ENR|=RCC_AHB2ENR_D2SRAM1EN|RCC_AHB2ENR_D2SRAM2EN|RCC_AHB2ENR_D2SRAM3EN;
 (void)RCC->AHB4ENR;
 output(EFFECTS_RUN_PORT,EFFECTS_RUN_PIN,false);output(EFFECTS_BYPASS_PORT,EFFECTS_BYPASS_PIN,false);output(EFFECTS_SYNC_PORT,EFFECTS_SYNC_PIN,true);
 EFFECTS_READY_PORT->MODER&=~(3u<<(EFFECTS_READY_PIN*2u));
 EFFECTS_READY_PORT->PUPDR=(EFFECTS_READY_PORT->PUPDR&~(3u<<(EFFECTS_READY_PIN*2u)))|(2u<<(EFFECTS_READY_PIN*2u));
 /* Passive electrical startup; autonomous fixture logic still gates every arm. */
 GPIOA->MODER|=3u<<8u;output(EFFECTS_SCLK_PORT,EFFECTS_SCLK_PIN,false);output(EFFECTS_MOSI_PORT,EFFECTS_MOSI_PIN,false);
 GPIOA->PUPDR&=~((3u<<8u)|(3u<<10u));GPIOB->PUPDR&=~(3u<<10u);
 for(unsigned p=4u;p<=6u;++p){GPIOF->MODER|=3u<<(p*2u);GPIOF->PUPDR&=~(3u<<(p*2u));}
 GPIOC->MODER&=~(3u<<26u);GPIOC->PUPDR=(GPIOC->PUPDR&~(3u<<26u))|(2u<<26u);
 output(GPIOB,0u,false);output(GPIOE,1u,false);output(GPIOB,14u,false);
 RCC->APB4ENR|=RCC_APB4ENR_VREFEN;(void)RCC->APB4ENR;
 VREFBUF->CSR=(VREFBUF->CSR&~VREFBUF_CSR_ENVR)|VREFBUF_CSR_HIZ;
 if((DBGMCU->IDCODE&0xfffu)!=0x450u||(RCC->CFGR&RCC_CFGR_SWS)||
    (RCC->CR&RCC_CR_HSIDIV)||(RCC->D1CFGR&(RCC_D1CFGR_D1CPRE|RCC_D1CFGR_HPRE))||
    (RCC->D2CFGR&(RCC_D2CFGR_D2PPRE1|RCC_D2CFGR_D2PPRE2))){output(GPIOB,14u,true);for(;;)__WFI();}
 /* CMSIS invalidates I-cache before enabling. D-cache remains disabled.
    No core/bus clock change; peripheral delays use the hardware timer. */
 SCB_EnableICache();
 RCC->APB1LENR|=RCC_APB1LENR_TIM5EN;(void)RCC->APB1LENR;
 TIM5->CR1=0u;TIM5->PSC=63u;TIM5->ARR=UINT32_MAX;TIM5->EGR=TIM_EGR_UG;TIM5->CR1=TIM_CR1_CEN;
 if(SysTick_Config(64000u)){output(GPIOB,14u,true);for(;;)__WFI();}
 size_t n=0;while(identity[n])++n;
 const volatile uint32_t *uid=(const volatile uint32_t *)UID_BASE;const char hex[]="0123456789abcdef";
 for(unsigned i=0;i<3u;++i)for(unsigned digit=0;digit<8u;++digit)identity[n++]=hex[(uid[i]>>(28u-digit*4u))&15u];
 identity[n]=0;
 app_init();platform_ui_off();bench_init(&protocol,&button,identity);bench_uart_init();
 (void)app_demo_start(); /* Standalone mode for matching NUCLEO-H753ZI fixtures. */
 for(;;){platform_poll();app_tick(ticks);}
}
