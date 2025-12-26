#include "fm13.h"
#include "main.h"

/* I2C handle from main */
extern I2C_HandleTypeDef hi2c1;

/* ================= CRC16 (MODBUS) ================= */
static uint16_t FM13_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 1)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

/* ================= Power ================= */
void FM13_PowerOn(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_Delay(20);
}

void FM13_PowerOff(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
}

/* ================= EEPROM WRITE ================= */
HAL_StatusTypeDef FM13_EEPROM_Write(uint16_t addr, uint8_t *data, uint8_t len)
{
    if (len == 0 || len > 4) return HAL_ERROR;

    uint8_t buf[16];
    uint8_t idx = 0;

    buf[idx++] = FM13_CMD_WRITE;
    buf[idx++] = addr & 0xFF;
    buf[idx++] = addr >> 8;
    buf[idx++] = len;

    for (uint8_t i = 0; i < len; i++)
        buf[idx++] = data[i];

    uint16_t crc = FM13_CRC16(buf, idx);
    buf[idx++] = crc & 0xFF;
    buf[idx++] = crc >> 8;

    HAL_StatusTypeDef ret =
        HAL_I2C_Master_Transmit(
            &hi2c1,
            FM13_I2C_ADDR << 1,
            buf,
            idx,
            100
        );

    HAL_Delay(10); // EEPROM write time
    return ret;
}

/* ================= EEPROM READ ================= */
HAL_StatusTypeDef FM13_EEPROM_Read(uint16_t addr, uint8_t len, uint8_t *rx)
{
    if (len % 4 != 0) return HAL_ERROR;

    uint8_t cmd[8];
    uint8_t idx = 0;

    cmd[idx++] = FM13_CMD_READ;
    cmd[idx++] = addr & 0xFF;
    cmd[idx++] = addr >> 8;
    cmd[idx++] = len & 0xFF;
    cmd[idx++] = len >> 8;

    uint16_t crc = FM13_CRC16(cmd, idx);
    cmd[idx++] = crc & 0xFF;
    cmd[idx++] = crc >> 8;

    if (HAL_I2C_Master_Transmit(
            &hi2c1,
            FM13_I2C_ADDR << 1,
            cmd,
            idx,
            100) != HAL_OK)
        return HAL_ERROR;

    return HAL_I2C_Master_Receive(
        &hi2c1,
        (FM13_I2C_ADDR << 1) | 1,
        rx,
        len + 3,   // flag + data + CRC
        100
    );
}

/* ================= Temperature ================= */
HAL_StatusTypeDef FM13_Temp_Start(void)
{
    uint8_t buf[5];

    buf[0] = FM13_CMD_GET_TEMP;
    buf[1] = FM13_TEMP_START_CFG;
    buf[2] = 0x00;

    uint16_t crc = FM13_CRC16(buf, 3);
    buf[3] = crc & 0xFF;
    buf[4] = crc >> 8;

    return HAL_I2C_Master_Transmit(
        &hi2c1,
        FM13_I2C_ADDR << 1,
        buf,
        5,
        100
    );
}

HAL_StatusTypeDef FM13_Temp_ReadRaw(uint16_t *raw)
{
    uint8_t rx[5];

    if (HAL_I2C_Master_Receive(
            &hi2c1,
            (FM13_I2C_ADDR << 1) | 1,
            rx,
            5,
            100) != HAL_OK)
        return HAL_ERROR;

    if (rx[0] != 0x00) return HAL_ERROR;

    *raw = ((uint16_t)rx[1] << 8) | rx[2];
    return HAL_OK;
}

float FM13_Temp_Decode(uint16_t raw)
{
    int16_t val = raw & 0x01FF;
    if (raw & (1 << 9))
        val = -val;

    return val / 10.0f;
}
