#pragma once
#include <stdint.h>

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
void bus_init(void);
int rd(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n);
int wr(uint8_t addr, uint8_t reg, uint8_t v);
