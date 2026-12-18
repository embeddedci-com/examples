/* H753 I2C1 master for the shared process-node environmental driver. */
#include "stm32h7xx.h"
#include "bus.h"
#include "i2ctarget.h"

int i2ct_active(void) { return 0; } /* Controller-only fixture. */

void bus_init(void)
{
    RCC->APB1LENR |= RCC_APB1LENR_I2C1EN;
    RCC->APB1LRSTR |= RCC_APB1LRSTR_I2C1RST;
    RCC->APB1LRSTR &= ~RCC_APB1LRSTR_I2C1RST;
    /* PB8 SCL, PB9 SDA, AF4 open drain. Weak internal pulls while pod is idle. */
    GPIOB->OTYPER |= 3u << 8;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(15u << 16)) | (5u << 16);
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~255u) | 0x44u;
    GPIOB->MODER = (GPIOB->MODER & ~(15u << 16)) | (10u << 16);
    /* 64 MHz PCLK1 / 8, low 42 ticks and high 38, plus filtering and rise time. */
    I2C1->TIMINGR = (7u << 28) | (10u << 20) | (2u << 16) | (37u << 8) | 41u;
    I2C1->CR1 = I2C_CR1_PE;
}

static int wait_flag(uint32_t flag)
{
    uint32_t start = HAL_GetTick();
    for (;;) {
        uint32_t s = I2C1->ISR;
        if ((s & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR)) ||
            HAL_GetTick() - start >= 10) {
            bus_init();
            return -1;
        }
        if (s & flag) return 0;
    }
}

static int transfer(uint8_t addr, uint8_t reg, uint8_t *data, unsigned count, int read)
{
    uint32_t base = (addr << 1) | I2C_CR2_START;
    I2C1->CR2 = base | (read ? (1u << 16) : ((2u << 16) | I2C_CR2_AUTOEND));
    if (wait_flag(I2C_ISR_TXIS)) return -1;
    I2C1->TXDR = reg;
    if (read) {
        if (wait_flag(I2C_ISR_TC)) return -1;
        I2C1->CR2 = base | I2C_CR2_RD_WRN | (count << 16) | I2C_CR2_AUTOEND;
        while (count--) {
            if (wait_flag(I2C_ISR_RXNE)) return -1;
            *data++ = I2C1->RXDR;
        }
    } else {
        if (wait_flag(I2C_ISR_TXIS)) return -1;
        I2C1->TXDR = *data;
    }
    if (wait_flag(I2C_ISR_STOPF)) return -1;
    I2C1->ICR = I2C_ICR_STOPCF;
    return 0;
}

int rd(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (!n || n > 255) return -1;
    return transfer(addr, reg, buf, n, 1);
}

int wr(uint8_t addr, uint8_t reg, uint8_t v)
{
    return transfer(addr, reg, &v, 1, 0);
}
