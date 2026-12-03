#include "stm32h7xx.h"
#include "bench_uart.h"
#define TX_CAP 4096u
static char tx[TX_CAP];
static uint32_t head, tail;

void bench_uart_init(void)
{
 /* UM2407: default ST-LINK VCP is USART3 PD8/PD9 AF7.
  * RM0433: explicitly select HSI kernel, prescaler /1, oversampling 16. */
 RCC->CR |= RCC_CR_HSIKERON;
 RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USART28SEL) |
                 RCC_D2CCIP2R_USART28SEL_0 | RCC_D2CCIP2R_USART28SEL_1;
 RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
 (void)RCC->APB1LENR;
 RCC->APB1LRSTR |= RCC_APB1LRSTR_USART3RST;
 RCC->APB1LRSTR &= ~RCC_APB1LRSTR_USART3RST;
 GPIOD->AFR[1] = (GPIOD->AFR[1] & ~0xFFu) | 0x77u;
 GPIOD->OTYPER &= ~((1u << 8u) | (1u << 9u));
 GPIOD->OSPEEDR &= ~((3u << 16u) | (3u << 18u));
 GPIOD->PUPDR = (GPIOD->PUPDR & ~((3u << 16u) | (3u << 18u))) | (1u << 18u);
 GPIOD->MODER = (GPIOD->MODER & ~((3u << 16u) | (3u << 18u))) |
                (2u << 16u) | (2u << 18u);
 USART3->CR1 = 0u; USART3->CR2 = 0u; USART3->CR3 = 0u;
 USART3->PRESC = 0u;
 USART3->BRR = 556u; /* 64 MHz / 115200, rounded. Nominal baud 115108. */
 USART3->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
 USART3->CR1 = USART_CR1_FIFOEN | USART_CR1_RE | USART_CR1_TE | USART_CR1_UE;
 head = 0u; tail = 0u;
}
static void enqueue(bench_protocol *p, const char *reply)
{
 uint32_t size = 0u;
 while (reply[size] != '\0') ++size;
 if (size > TX_CAP - 1u - ((head - tail) & (TX_CAP - 1u))) {
  /* Never block the expiry/STOP path behind an unread response. */
  bench_transport_fault(p); head = tail = 0u; return;
 }
 for (uint32_t i = 0u; i < size; ++i) {
  tx[head] = reply[i]; head = (head + 1u) & (TX_CAP - 1u);
 }
}
void bench_uart_service(bench_protocol *p, uint32_t now)
{
 char reply[BENCH_REPLY_CAP];
 if (bench_poll(p, now, reply)) enqueue(p, reply);
 for (uint32_t i = 0u; i < 16u; ++i) {
  uint32_t status = USART3->ISR;
  if ((status & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)) != 0u) {
   bench_transport_fault(p);
   USART3->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
   USART3->RQR = USART_RQR_RXFRQ;
   head = tail = 0u;
   break;
  }
  if ((status & USART_ISR_RXNE_RXFNE) == 0u) break;
  uint8_t byte = (uint8_t)USART3->RDR;
  if (bench_feed(p, byte, now, reply)) enqueue(p, reply);
 }
 for (uint32_t i = 0u; i < 16u && head != tail; ++i) {
  if ((USART3->ISR & USART_ISR_TXE_TXFNF) == 0u) break;
  USART3->TDR = (uint8_t)tx[tail]; tail = (tail + 1u) & (TX_CAP - 1u);
 }
}
