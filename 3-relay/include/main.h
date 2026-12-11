#ifndef SAFEWEAR_MAIN_H
#define SAFEWEAR_MAIN_H
#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <stdint.h>
extern I2C_HandleTypeDef hi2c1, hi2c2;
extern SPI_HandleTypeDef hspi1;
extern UART_HandleTypeDef huart1;
void board_delay_us(uint32_t us);
bool board_i2c_recover(I2C_HandleTypeDef *bus);
void board_feedback(bool active, bool fault, uint32_t now);
void board_alarm_accept(uint32_t now);
void board_init(void);
void board_watchdog_start(void);
void board_watchdog_feed(void);
#endif
