#include "vl53l1_platform.h"
#include "main.h"

extern I2C_HandleTypeDef hi2c1;

#define I2C_TIMEOUT 100

int8_t VL53L1_WrByte(uint16_t dev, uint16_t reg, uint8_t data)
{
    uint8_t buf[3];
    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;
    buf[2] = data;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 3, I2C_TIMEOUT) != HAL_OK)
        return -1;

    return 0;
}

int8_t VL53L1_WrWord(uint16_t dev, uint16_t reg, uint16_t data)
{
    uint8_t buf[4];
    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;
    buf[2] = data >> 8;
    buf[3] = data & 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 4, I2C_TIMEOUT) != HAL_OK)
        return -1;

    return 0;
}

int8_t VL53L1_WrDWord(uint16_t dev, uint16_t reg, uint32_t data)
{
    uint8_t buf[6];
    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;
    buf[2] = (data >> 24) & 0xFF;
    buf[3] = (data >> 16) & 0xFF;
    buf[4] = (data >> 8) & 0xFF;
    buf[5] = data & 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 6, I2C_TIMEOUT) != HAL_OK)
        return -1;

    return 0;
}

int8_t VL53L1_RdByte(uint16_t dev, uint16_t reg, uint8_t *data)
{
    uint8_t buf[2];
    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 2, I2C_TIMEOUT) != HAL_OK)
        return -1;

    if (HAL_I2C_Master_Receive(&hi2c1, dev, data, 1, I2C_TIMEOUT) != HAL_OK)
        return -1;

    return 0;
}

int8_t VL53L1_RdWord(uint16_t dev, uint16_t reg, uint16_t *data)
{
    uint8_t buf[2];
    uint8_t recv[2];

    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 2, I2C_TIMEOUT) != HAL_OK)
        return -1;

    if (HAL_I2C_Master_Receive(&hi2c1, dev, recv, 2, I2C_TIMEOUT) != HAL_OK)
        return -1;

    *data = (recv[0] << 8) | recv[1];
    return 0;
}

int8_t VL53L1_RdDWord(uint16_t dev, uint16_t reg, uint32_t *data)
{
    uint8_t buf[2];
    uint8_t recv[4];

    buf[0] = reg >> 8;
    buf[1] = reg & 0xFF;

    if (HAL_I2C_Master_Transmit(&hi2c1, dev, buf, 2, I2C_TIMEOUT) != HAL_OK)
        return -1;

    if (HAL_I2C_Master_Receive(&hi2c1, dev, recv, 4, I2C_TIMEOUT) != HAL_OK)
        return -1;

    *data = (recv[0] << 24) | (recv[1] << 16) | (recv[2] << 8) | recv[3];
    return 0;
}

int8_t VL53L1_WaitMs(uint16_t dev, int32_t wait_ms)
{
    HAL_Delay(wait_ms);
    return 0;
}
