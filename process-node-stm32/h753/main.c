/* MB1364 digital process-node. USART1 PB6/PB7, I2C1 PB8/PB9, HSI 64 MHz. */
#include "stm32h7xx.h"
#include "bus.h"
#include "env.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include <stdlib.h>

static volatile uint32_t ticks;
void SysTick_Handler(void) { ++ticks; }
uint32_t HAL_GetTick(void) { return ticks; }
void HAL_Delay(uint32_t ms)
{
    uint32_t t = ticks;
    while (ticks - t < ms) {}
}

static const char *reset_reason(void)
{
    uint32_t flags = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    if (flags & RCC_RSR_IWDG1RSTF) return "iwdg";
    if (flags & RCC_RSR_SFTRSTF) return "software";
    if (flags & RCC_RSR_PORRSTF) return "power-on";
    if (flags & RCC_RSR_BORRSTF) return "brownout";
    if (flags & RCC_RSR_PINRSTF) return "pin";
    return "unknown";
}

static void reply(const char *fmt, ...) __attribute__((format(printf,1,2)));
static void reply(const char *fmt, ...)
{
    char line[240];
    va_list args;
    va_start(args, fmt);
    vsnprintf(line, sizeof(line), fmt, args);
    va_end(args);
    for (char *p = line; *p; p++) {
        while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {}
        USART1->TDR = *p;
    }
    while (!(USART1->ISR & USART_ISR_TC)) {}
}

static void print_env(void)
{
    const env_state_t *e = env_state();
    const char *states[] = {"absent", "ok", "lost"};
    const char *chips[] = {"none", "bmp280", "bme280"};
    int t = e->temp_dc, h = e->hum_dpct;
    reply("ENV driver=%s status=%s chip=%s addr=%02x temp_c=%s%d.%d press_pa=%lu "
          "hum_pct=%d.%d reads=%lu fails=%lu\r\n",
          env_enabled() ? "on" : "off", states[e->status], chips[e->chip], e->addr,
          t < 0 ? "-" : "", abs(t)/10, abs(t)%10, (unsigned long)e->press_pa,
          h/10, h%10, (unsigned long)e->reads, (unsigned long)e->fails);
}

static const char *cause;
static uint32_t boot_ms;
static void command(const char *s)
{
    if (!strcmp(s, "info")) {
        reply("INFO fw=process-node version=0.1.0 board=h753 build=\"%s %s\" "
              "uptime_ms=%lu boot_ms=%lu reset=%s\r\n",
              __DATE__, __TIME__, (unsigned long)ticks, (unsigned long)boot_ms, cause);
    } else if (!strcmp(s, "reset")) {
        reply("RESET: rebooting\r\n");
        NVIC_SystemReset();
    } else if (!strcmp(s, "wdt stall")) {
        reply("WDT stall\r\n");
        for (;;) {}
    } else if (!strcmp(s, "env") || !strcmp(s, "env on") || !strcmp(s, "env off")) {
        if (s[3]) env_set_enabled(!strcmp(s, "env on"));
        print_env();
    } else {
        reply("ERR supported: info reset wdt stall env [on|off]\r\n");
    }
}

int main(void)
{
    PWR->CR3 = (PWR->CR3 & ~(PWR_CR3_SCUEN | PWR_CR3_BYPASS)) | PWR_CR3_LDOEN;
    while (!(PWR->CSR1 & PWR_CSR1_ACTVOSRDY)) {}
    cause = reset_reason();
    SysTick_Config(64000);
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(255u << 24)) | (0x77u << 24);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(15u << 12)) | (5u << 12);
    GPIOB->MODER = (GPIOB->MODER & ~(15u << 12)) | (10u << 12);
    USART1->BRR = (64000000u + 57600u) / 115200u;
    USART1->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    HAL_Delay(200);
    IWDG1->KR = 0xCCCC;
    IWDG1->KR = 0x5555;
    IWDG1->PR = 4; /* LSI / 64, nominal 2 seconds */
    IWDG1->RLR = 1000;
    while (IWDG1->SR) {}
    env_init();
    boot_ms = ticks;
    reply("PROCESS-NODE: stm32h753\r\nAPP_OK\r\n");
    char line[80];
    unsigned n = 0;
    for (;;) {
        IWDG1->KR = 0xAAAA;
        if (USART1->ISR & USART_ISR_ORE) {
            USART1->ICR = USART_ICR_ORECF;
            n = sizeof(line);
        }
        if (USART1->ISR & USART_ISR_RXNE_RXFNE) {
            char c = USART1->RDR;
            if (c == '\r' || c == '\n') {
                if (n && n < sizeof(line)) {
                    line[n] = 0;
                    command(line);
                }
                n = 0;
            } else if (n < sizeof(line)) line[n++] = c;
        }
        if (!n && env_due(ticks)) env_tick(ticks);
    }
}
