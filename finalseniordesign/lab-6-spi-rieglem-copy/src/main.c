#include "stm32f0xx.h"
#include "clock.h"
#include "bme280.h"
#include <stdio.h>

// Map printf -> USART5 via syscalls.c weak hook
int __io_putchar(int ch) {
    while (!(USART5->ISR & USART_ISR_TXE)) {}
    USART5->TDR = (uint8_t)ch;
    return ch;
}

static void usart5_init_115200(void)
{
    // Clocks
    RCC->AHBENR  |= RCC_AHBENR_GPIOCEN | RCC_AHBENR_GPIODEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART5EN;

    // PC12 = TX (AF2), PD2 = RX (AF2)
    GPIOC->MODER &= ~(3u<<(12*2));
    GPIOC->MODER |=  (2u<<(12*2));
    GPIOC->AFR[1] &= ~(0xFu<<((12-8)*4));
    GPIOC->AFR[1] |=  (2u  <<((12-8)*4));      // AF2

    GPIOD->MODER &= ~(3u<<(2*2));
    GPIOD->MODER |=  (2u<<(2*2));
    GPIOD->AFR[0] &= ~(0xFu<<(2*4));
    GPIOD->AFR[0] |=  (2u  <<(2*4));           // AF2

    USART5->CR1 = 0; USART5->CR2 = 0; USART5->CR3 = 0;
    USART5->BRR = (uint16_t)(48000000/115200); // 416
    USART5->CR1 |= USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    while(!(USART5->ISR & USART_ISR_TEACK));
    while(!(USART5->ISR & USART_ISR_REACK));
}

int main(void)
{
    internal_clock();                     // your 48 MHz PLL setup  :contentReference[oaicite:17]{index=17}
    usart5_init_115200();

    printf("\r\nBME280 SPI demo (STM32F0 + USART5)\r\n");

    bme280_gpio_spi_init();

    bme280_calib_t cal;
    if (bme280_init(&cal) != 0) {
        printf("BME280 not found (wrong ID)\r\n");
        for(;;);
    }
    printf("BME280 OK\r\n");

    bme280_reading_t r;
    for(;;) {
        if (bme280_read_forced(&cal, &r) == 0) {
            printf("T=%.2f C, P=%.2f Pa, RH=%.2f %%\r\n",
                   r.temperature_c, r.pressure_pa, r.humidity_rh);
        } else {
            printf("read error\r\n");
        }
        // crude delay ~500 ms
        for (volatile uint32_t i=0; i<24000000; ++i) __asm__ volatile("nop");
    }
}
