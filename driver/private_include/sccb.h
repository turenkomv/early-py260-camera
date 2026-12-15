/*
 * This file is part of the OpenMV project.
 * Copyright (c) 2013/2014 Ibrahim Abdelkader <i.abdalkader@gmail.com>
 * This work is licensed under the MIT license, see the file LICENSE for details.
 *
 * SCCB (I2C like) driver.
 *
 */
#ifndef __SCCB_H__
#define __SCCB_H__
#include <stdint.h>
int SCCB_Init(int pin_sda, int pin_scl);
int SCCB_Use_Port(int sccb_i2c_port);
int SCCB_Deinit(void);
int SCCB_Probe(uint8_t slv_addr);
uint8_t SCCB_Read(uint8_t slv_addr, uint8_t reg);
int SCCB_Write(uint8_t slv_addr, uint8_t reg, uint8_t data);
/* Both reads return a byte (0..255), or -1 on a bus error. */
int SCCB_Read16(uint8_t slv_addr, uint16_t reg);
int SCCB_Read16_With_Status(uint8_t slv_addr, uint16_t reg, uint32_t timeout_ms);
int SCCB_Write16(uint8_t slv_addr, uint16_t reg, uint8_t data);
int SCCB_Write16_With_Timeout(uint8_t slv_addr, uint16_t reg, uint8_t data, uint32_t timeout_ms);
uint16_t SCCB_Read_Addr16_Val16(uint8_t slv_addr, uint16_t reg);
int SCCB_Write_Addr16_Val16(uint8_t slv_addr, uint16_t reg, uint16_t data);
#endif // __SCCB_H__
