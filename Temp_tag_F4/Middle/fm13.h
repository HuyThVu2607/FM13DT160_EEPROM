#ifndef __FM13_H
#define __FM13_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* ========== I2C address (7-bit) ========== */
#define FM13_I2C_ADDR     0x48

/* ========== EEPROM commands ========== */
#define FM13_CMD_READ     0xB1
#define FM13_CMD_WRITE    0xB3

/* ========== Temperature commands ========== */
#define FM13_CMD_GET_TEMP   0xC0
#define FM13_TEMP_START_CFG 0x04
#define FM13_TEMP_READ_CFG  0x84

/* ========== API ========== */

/* Power control */
void FM13_PowerOn(void);
void FM13_PowerOff(void);

/* EEPROM */
HAL_StatusTypeDef FM13_EEPROM_Write(uint16_t addr, uint8_t *data, uint8_t len);
HAL_StatusTypeDef FM13_EEPROM_Read(uint16_t addr, uint8_t len, uint8_t *rx);

/* Temperature */
HAL_StatusTypeDef FM13_Temp_Start(void);
HAL_StatusTypeDef FM13_Temp_ReadRaw(uint16_t *raw);
float FM13_Temp_Decode(uint16_t raw);

#endif /* __FM13_H */
