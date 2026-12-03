#ifndef EFFECTS_PINS_H
#define EFFECTS_PINS_H
#include <stdbool.h>
/* Effects J1 electrical numbers, NOT a breakout terminal layout.
   All 20 pins/power/returns: effects_wiring.json and IDC-HOOKUP.txt.
   SCLK/MOSI/SYNC each require a physical 220 ohm source resistor near Nucleo. */
#define EFFECTS_WIRING_ID "effects_idc_v1"
#define EFFECTS_SCLK_PORT GPIOA
#define EFFECTS_SCLK_PIN 5u  /* J1.5 -> CN12.11 */
#define EFFECTS_MOSI_PORT GPIOB
#define EFFECTS_MOSI_PIN 5u  /* J1.7 -> CN12.29 */
#define EFFECTS_SYNC_PORT GPIOD
#define EFFECTS_SYNC_PIN 14u /* J1.9 -> CN12.46, active low */
#define EFFECTS_RUN_PORT GPIOD
#define EFFECTS_RUN_PIN 15u  /* J1.11 -> CN12.48, active high */
#define EFFECTS_BYPASS_PORT GPIOD
#define EFFECTS_BYPASS_PIN 13u /* J1.12 -> CN12.41: LOW=bypass, HIGH=FX */
#define EFFECTS_READY_PORT GPIOD
#define EFFECTS_READY_PIN 12u /* J1.16 -> CN12.43: HIGH=CCA rail ready */
#define EFFECTS_READY_EXTI_PORT 3u /* SYSCFG EXTI port D */
#define EFFECTS_READY_MASK (1u<<EFFECTS_READY_PIN)
#define EFFECTS_READY_ACTIVE_HIGH 1u
#define EFFECTS_BYPASS_ACTIVE_HIGH 0u
#define ADAPTER_PULL_PORT GPIOE
#define ADAPTER_PULL_FIRST_PIN 2u /* PE2/3/4; never PA5/PB5/PD14 */
/* U25 non-inverting -> U3 SEL: A/DAC_BYP at 0, B/FX at 1. */
static inline bool effects_bypass_level(bool bypass){return !bypass;}
#endif
