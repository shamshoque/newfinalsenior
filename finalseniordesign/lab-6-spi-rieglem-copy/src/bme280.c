#include "bme280.h"

// ---- Small helpers -------------------------------------------------
static inline void cs_low(void)  { BME_CS_GPIO->BSRR = (1u << (BME_CS_PIN + 16)); }
static inline void cs_high(void) { BME_CS_GPIO->BSRR = (1u <<  BME_CS_PIN); }

static uint8_t spi1_xfer(uint8_t byte)
{
    // Wait until TXE set
    while(!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t*)&SPI1->DR = byte;
    // Wait for RXNE
    while(!(SPI1->SR & SPI_SR_RXNE)) {}
    return *(volatile uint8_t*)&SPI1->DR;
}

static void spi1_write_reg(uint8_t reg, uint8_t val)
{
    cs_low();
    spi1_xfer(reg & 0x7F);   // RW=0 per BME SPI control byte
    spi1_xfer(val);
    cs_high();
}

static void spi1_read_multi(uint8_t reg, uint8_t *buf, int len)
{
    cs_low();
    spi1_xfer(reg | 0x80);   // RW=1 for read
    for(int i=0;i<len;i++) buf[i] = spi1_xfer(0x00);
    cs_high();
}

// ---- Public: SPI + GPIO init ---------------------------------------
void bme280_gpio_spi_init(void)
{
    // Clocks
    RCC->AHBENR  |= RCC_AHBENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;

    // PA4 = CS (GPIO output push-pull)
    GPIOA->MODER &= ~(3u << (BME_CS_PIN*2));
    GPIOA->MODER |=  (1u << (BME_CS_PIN*2));
    GPIOA->OTYPER &= ~(1u << BME_CS_PIN);
    GPIOA->OSPEEDR |= (3u << (BME_CS_PIN*2));
    GPIOA->PUPDR &= ~(3u << (BME_CS_PIN*2));
    cs_high();

    // PA5=SCK, PA6=MISO, PA7=MOSI as AF0
    // SCK
    GPIOA->MODER &= ~((3u<<(5*2))|(3u<<(6*2))|(3u<<(7*2)));
    GPIOA->MODER |=  ((2u<<(5*2))|(2u<<(6*2))|(2u<<(7*2)));
    GPIOA->AFR[0] &= ~((0xFu<<(5*4))|(0xFu<<(6*4))|(0xFu<<(7*4))); // AF0

    // SPI1 reset/disable, config: master, mode0, 8-bit, SSM/SSI, ~3MHz
    SPI1->CR1 = 0;
    SPI1->CR1 |= SPI_CR1_MSTR;                        // Master
    SPI1->CR1 &= ~(SPI_CR1_CPOL | SPI_CR1_CPHA);      // Mode 0 (BME supports 00 or 11)
    SPI1->CR1 &= ~SPI_CR1_LSBFIRST;                   // MSB first
    SPI1->CR1 |= SPI_CR1_SSM | SPI_CR1_SSI;           // Software NSS

    // Baud rate = fPCLK/16: BR[2:0]=0b011 for ~3MHz @48MHz (<10MHz limit)
    SPI1->CR1 &= ~SPI_CR1_BR;
    SPI1->CR1 |= (0b011 << SPI_CR1_BR_Pos);

    SPI1->CR2 = 0;
    SPI1->CR2 |= (7u << SPI_CR2_DS_Pos);              // 8-bit data
    SPI1->CR2 |= SPI_CR2_FRXTH;                       // RXNE when >= 1 byte

    SPI1->CR1 |= SPI_CR1_SPE;                         // Enable SPI
    // RM0091 config steps & CPOL/CPHA meaning.  :contentReference[oaicite:8]{index=8} :contentReference[oaicite:9]{index=9}
}

// ---- BME280 register map we use ------------------------------------
enum {
    REG_ID        = 0xD0,
    REG_RESET     = 0xE0,
    REG_CTRL_HUM  = 0xF2,
    REG_STATUS    = 0xF3,
    REG_CTRL_MEAS = 0xF4,
    REG_CONFIG    = 0xF5,
    REG_PRESS_MSB = 0xF7, // F7..F9, then FE..F7 temp, FD..FE hum etc.
    REG_TEMP_MSB  = 0xFA,
    REG_HUM_MSB   = 0xFD
};

// ---- Compensation data loader --------------------------------------
static void read_calibration(bme280_calib_t *c)
{
    uint8_t buf[26];
    spi1_read_multi(0x88, buf, 26);
    c->dig_T1 = (uint16_t)(buf[1]<<8 | buf[0]);
    c->dig_T2 = (int16_t)(buf[3]<<8 | buf[2]);
    c->dig_T3 = (int16_t)(buf[5]<<8 | buf[4]);

    c->dig_P1 = (uint16_t)(buf[7]<<8 | buf[6]);
    c->dig_P2 = (int16_t)(buf[9]<<8 | buf[8]);
    c->dig_P3 = (int16_t)(buf[11]<<8 | buf[10]);
    c->dig_P4 = (int16_t)(buf[13]<<8 | buf[12]);
    c->dig_P5 = (int16_t)(buf[15]<<8 | buf[14]);
    c->dig_P6 = (int16_t)(buf[17]<<8 | buf[16]);
    c->dig_P7 = (int16_t)(buf[19]<<8 | buf[18]);
    c->dig_P8 = (int16_t)(buf[21]<<8 | buf[20]);
    c->dig_P9 = (int16_t)(buf[23]<<8 | buf[22]);
    c->dig_H1 = buf[25];

    uint8_t hbuf[7];
    spi1_read_multi(0xE1, hbuf, 7);
    c->dig_H2 = (int16_t)(hbuf[1]<<8 | hbuf[0]);
    c->dig_H3 = hbuf[2];
    c->dig_H4 = (int16_t)((hbuf[3]<<4) | (hbuf[4] & 0x0F));
    c->dig_H5 = (int16_t)((hbuf[5]<<4) | (hbuf[4] >> 4));
    c->dig_H6 = (int8_t)hbuf[6];
}

// ---- Fixed-point compensation (from datasheet algorithms) ----------
static int32_t compensate_T(bme280_calib_t *c, int32_t adc_T)
{
    int32_t var1  = ((((adc_T>>3) - ((int32_t)c->dig_T1<<1))) * ((int32_t)c->dig_T2)) >> 11;
    int32_t var2  = (((((adc_T>>4) - ((int32_t)c->dig_T1)) * ((adc_T>>4) - ((int32_t)c->dig_T1))) >> 12) *
                    ((int32_t)c->dig_T3)) >> 14;
    c->t_fine = var1 + var2;
    return (c->t_fine * 5 + 128) >> 8; // °C * 100
}

static uint32_t compensate_P(const bme280_calib_t *c, int32_t adc_P)
{
    int64_t var1 = (int64_t)c->t_fine - 128000;
    int64_t var2 = var1 * var1 * (int64_t)c->dig_P6;
    var2 = var2 + ((var1 * (int64_t)c->dig_P5) << 17);
    var2 = var2 + (((int64_t)c->dig_P4) << 35);
    var1 = ((var1 * var1 * (int64_t)c->dig_P3) >> 8) + ((var1 * (int64_t)c->dig_P2) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)c->dig_P1) >> 33;

    if (var1 == 0) return 0; // avoid div by zero

    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)c->dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)c->dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)c->dig_P7) << 4);
    return (uint32_t)p; // Pa * 256
}

static uint32_t compensate_H(const bme280_calib_t *c, int32_t adc_H)
{
    int32_t v_x1_u32r = c->t_fine - ((int32_t)76800);
    v_x1_u32r = (((((adc_H << 14) - (((int32_t)c->dig_H4) << 20) - (((int32_t)c->dig_H5) * v_x1_u32r)) + 16384) >> 15) *
                 (((((((v_x1_u32r * ((int32_t)c->dig_H6)) >> 10) * (((v_x1_u32r * ((int32_t)c->dig_H3)) >> 11) + 32768)) >> 10) + 2097152) *
                 ((int32_t)c->dig_H2) + 8192) >> 14)); /////////
    v_x1_u32r = v_x1_u32r - (((((v_x1_u32r >> 15) * (v_x1_u32r >> 15)) >> 7) * ((int32_t)c->dig_H1)) >> 4);
    if (v_x1_u32r < 0) v_x1_u32r = 0;
    if (v_x1_u32r > 419430400) v_x1_u32r = 419430400;
    return (uint32_t)(v_x1_u32r >> 12); // %RH * 1024
}

// ---- Init & one-shot read -----------------------------------------
int bme280_init(bme280_calib_t *cal)
{
    // Verify chip ID == 0x60
    uint8_t id = 0;
    spi1_read_multi(REG_ID, &id, 1);
    if (id != 0x60) return -1;                 // chip_id register 0xD0 is 0x60. :contentReference[oaicite:10]{index=10}

    // Soft reset (optional), then wait for NVM copy to finish
    spi1_write_reg(REG_RESET, 0xB6);           // reset register behavior. :contentReference[oaicite:11]{index=11}
    // Wait im_update==0 and measuring==0
    for (volatile int i=0; i<480000; ++i) __asm__ volatile("nop"); // ~10ms @48MHz (simple delay)

    // Read calibration
    read_calibration(cal);

    // ctrl_hum: oversampling x1
    spi1_write_reg(REG_CTRL_HUM, 0x01);        // ctrl_hum write becomes effective after ctrl_meas. :contentReference[oaicite:12]{index=12}

    // config: IIR filter off (0), standby don't care in forced mode
    spi1_write_reg(REG_CONFIG, 0x00);

    return 0;
}

// Do a forced one-shot measurement with osrs_t=osrs_p=osrs_h=1
int bme280_read_forced(const bme280_calib_t *cal, bme280_reading_t *out)
{
    // ctrl_meas: temp x1 (001), press x1 (001), mode=forced (01)
    spi1_write_reg(REG_CTRL_MEAS, (1<<5) | (1<<2) | 0x01);

    // Wait measuring bit to clear
    while (1) {
        uint8_t st = 0; spi1_read_multi(REG_STATUS, &st, 1);
        if ((st & 0x08) == 0) break;           // measuring[3] == 0 means ready. :contentReference[oaicite:13]{index=13}
    }

    uint8_t raw[8];
    spi1_read_multi(REG_PRESS_MSB, raw, 8);   // P[20], T[20], H[16] in order

    int32_t adc_P = ((int32_t)raw[0]<<12) | ((int32_t)raw[1]<<4) | (raw[2]>>4);
    int32_t adc_T = ((int32_t)raw[3]<<12) | ((int32_t)raw[4]<<4) | (raw[5]>>4);
    int32_t adc_H = ((int32_t)raw[6]<<8)  |  raw[7];

    // Reuse a non-const copy to capture t_fine
    bme280_calib_t c = *cal;
    int32_t T100 = compensate_T(&c, adc_T);                 // °C * 100
    uint32_t P256 = compensate_P(&c, adc_P);                // Pa * 256
    uint32_t H1024= compensate_H(&c, adc_H);                // % * 1024

    out->temperature_c = T100 / 100.0f;
    out->pressure_pa   = P256 / 256.0f;
    out->humidity_rh   = H1024 / 1024.0f;
    return 0;
}
