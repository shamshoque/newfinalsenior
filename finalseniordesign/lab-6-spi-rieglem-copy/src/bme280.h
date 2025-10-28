#ifndef BME280_H
#define BME280_H

#include "stm32f0xx.h"
#include <stdint.h>

typedef struct {
    int32_t  t_fine;
    uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
    uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4; int16_t dig_P5;
    int16_t  dig_P6; int16_t dig_P7; int16_t dig_P8; int16_t dig_P9;
    uint8_t  dig_H1; int16_t dig_H2; uint8_t dig_H3; int16_t dig_H4; int16_t dig_H5; int8_t dig_H6;
} bme280_calib_t;

typedef struct {
    float temperature_c;   // °C
    float pressure_pa;     // Pa
    float humidity_rh;     // %RH
} bme280_reading_t;

// GPIO assignments
#define BME_CS_GPIO      GPIOA
#define BME_CS_PIN       4

void bme280_gpio_spi_init(void);     // config PA4/5/6/7 and SPI1 (mode0, ~3MHz)
int  bme280_init(bme280_calib_t *cal);  // returns 0 on success (chip ID 0x60)
int  bme280_read_forced(const bme280_calib_t *cal, bme280_reading_t *out); // one-shot

#endif
