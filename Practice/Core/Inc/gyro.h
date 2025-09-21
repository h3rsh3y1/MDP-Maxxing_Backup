/*
 * gyro.h
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */



#ifndef GYRO_H
#define GYRO_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

// I2C handle lives in main.c
extern I2C_HandleTypeDef hi2c2;

// Owned by main.c
extern volatile uint8_t  gyro_ready;
extern volatile float    yaw_rate_dps;
extern volatile float    yaw_angle_deg;
extern volatile uint8_t  ICM_addr;

// Register definitions (copied from main.c)
#define ICM_REG_BANK_SEL      0x7F
#define ICM_REG_WHO_AM_I      0x00
#define ICM_REG_USER_CTRL     0x03
#define ICM_REG_PWR_MGMT_1    0x06
#define ICM_REG_PWR_MGMT_2    0x07
#define ICM_REG_GYRO_XOUT_H   0x33  // then Y at 0x35, Z at 0x37

// API moved from main.c
HAL_StatusTypeDef icm_write(uint8_t addr7, uint8_t reg, uint8_t val);
HAL_StatusTypeDef icm_read(uint8_t addr7, uint8_t reg, uint8_t *val);
HAL_StatusTypeDef icm_select_bank(uint8_t addr7, uint8_t bank);
int  icm_probe(void);
void icm_wake_enable_gyro(void);
HAL_StatusTypeDef icm_read_gyro_xyz(int16_t *gx, int16_t *gy, int16_t *gz);


#endif
