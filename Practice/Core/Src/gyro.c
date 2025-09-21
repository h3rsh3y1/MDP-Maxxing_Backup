/*
 * gyro.c
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */


#include "gyro.h"

HAL_StatusTypeDef icm_write(uint8_t addr7, uint8_t reg, uint8_t val) {
    return HAL_I2C_Mem_Write(&hi2c2, (addr7<<1), reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}
HAL_StatusTypeDef icm_read(uint8_t addr7, uint8_t reg, uint8_t *val) {
    return HAL_I2C_Mem_Read(&hi2c2, (addr7<<1), reg, I2C_MEMADD_SIZE_8BIT, val, 1, 10);
}
HAL_StatusTypeDef icm_select_bank(uint8_t addr7, uint8_t bank) { // 0..3
    uint8_t b = (uint8_t)(bank << 4);
    return icm_write(addr7, ICM_REG_BANK_SEL, b);
}

// Copied from your main.c (logic intact)
int icm_probe(void) {
    const uint8_t addrs[2] = { 0x68, 0x69 };
    for (int i=0; i<2; ++i) {
        uint8_t who=0;
        icm_select_bank(addrs[i], 0);
        if (icm_read(addrs[i], ICM_REG_WHO_AM_I, &who) == HAL_OK && who == 0xEA) {
            ICM_addr = addrs[i];
            return 1;
        }
    }
    return 0;
}

void icm_wake_enable_gyro(void)
{
    icm_select_bank(ICM_addr, 0);
    // Clear sleep, select clock
    icm_write(ICM_addr, ICM_REG_PWR_MGMT_1, 0x01);
    HAL_Delay(10);
    // Enable gyro + accel
    icm_write(ICM_addr, ICM_REG_PWR_MGMT_2, 0x00);
    HAL_Delay(10);
}

HAL_StatusTypeDef icm_read_gyro_xyz(int16_t *gx, int16_t *gy, int16_t *gz)
{
    uint8_t buf[6];
    if (icm_select_bank(ICM_addr, 0) != HAL_OK) return HAL_ERROR;
    if (HAL_I2C_Mem_Read(&hi2c2, (ICM_addr<<1), ICM_REG_GYRO_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, 6, 100) != HAL_OK) return HAL_ERROR;
    *gx = (int16_t)((buf[0]<<8)|buf[1]);
    *gy = (int16_t)((buf[2]<<8)|buf[3]);
    *gz = (int16_t)((buf[4]<<8)|buf[5]);
    return HAL_OK;
}
