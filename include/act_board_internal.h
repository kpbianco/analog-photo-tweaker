#ifndef ACT_BOARD_INTERNAL_H
#define ACT_BOARD_INTERNAL_H

#include "stm32h7xx.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
 ACT_UI_SPI_INIT = 7u, /* SD initialization: PLL2Q / 256. */
 ACT_UI_SPI_RUN = 7u,  /* Schmitt return path: PLL2Q / 256, <= 322.265625 kHz. */
 ACT_UI_SPI_LCD = 6u   /* ILI9341 writes: PLL2Q / 128, <= 644.53125 kHz. */
} act_ui_spi_divider;

bool act_fast_io_init(void);

bool act_ui_quiesce(void);
void act_storage_invalidate(void);
bool act_ui_transfer(const uint8_t *tx, uint8_t *rx, size_t length,
                     act_ui_spi_divider divider);
void act_ui_force_safe(void);
void act_gpio_write(GPIO_TypeDef *port, unsigned pin, bool high);
void act_lcd_select(bool selected);
void act_lcd_data_mode(bool data);
void act_lcd_reset(bool high);
bool act_sd_select(bool selected);
void act_record_hw_fault(uint32_t fault);

#endif
