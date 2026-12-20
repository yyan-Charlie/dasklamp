#ifndef LAMP_ENV_H
#define LAMP_ENV_H
#include "stm32f1xx_hal.h"
/* Call after MX_GPIO_Init() and MX_I2C1_Init(). */
HAL_StatusTypeDef Env_Init(I2C_HandleTypeDef *bus);
/* Call repeatedly in the main while loop. Blocks for about 25ms every 2s. */
void Env_Task(void);
void Env_ShowTime(uint8_t hour, uint8_t minute, uint8_t second);
void Env_ShowEditTime(uint8_t mode,
                      uint8_t hour,
                      uint8_t minute);
#endif
