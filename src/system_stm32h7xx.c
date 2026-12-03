#include "stm32h7xx.h"

uint32_t SystemCoreClock = 64000000u;
uint32_t SystemD2Clock = 64000000u;

void ExitRun0Mode(void)
{
 PWR->CR3 |= PWR_CR3_LDOEN;
 for (volatile uint32_t timeout = 2000000u;
      timeout != 0u && (PWR->CSR1 & PWR_CSR1_ACTVOSRDY) == 0u;
      --timeout) {
 }
}

void SystemInit(void)
{
 SCB->CPACR |= (3UL << (10u * 2u)) | (3UL << (11u * 2u));
 __DSB();
 __ISB();
 SCB->VTOR = FLASH_BASE;
 SCB->CCR |= SCB_CCR_STKALIGN_Msk;
}

void SystemCoreClockUpdate(void)
{
 /* The ACT target intentionally leaves the CPU and bus clocks on HSI/64 MHz. */
 SystemCoreClock = 64000000u;
 SystemD2Clock = 64000000u;
}

void __libc_init_array(void)
{
 /* No C++ constructors or hosted C runtime are linked into this image. */
}
