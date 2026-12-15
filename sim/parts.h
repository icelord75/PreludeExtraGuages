/*
 * Virtual parts for the PreludeExtraGuages emulator (simavr).
 */
#ifndef PRELUDE_SIM_PARTS_H
#define PRELUDE_SIM_PARTS_H

#include <stdint.h>
#include "sim_avr.h"
#include "sim_irq.h"

/* ---- Generic I2C slave on the simavr TWI bus ---------------------------- */

struct i2c_slave;
typedef void (*i2c_write_cb)(struct i2c_slave *s, uint8_t index, uint8_t byte);
typedef uint8_t (*i2c_read_cb)(struct i2c_slave *s, uint8_t index);

typedef struct i2c_slave {
        avr_t *avr;
        avr_irq_t *irq;        /* TWI_IRQ_COUNT irqs */
        uint8_t addr;          /* 7-bit address */
        uint8_t selected;      /* 8-bit address+R/W while selected, 0 otherwise */
        uint8_t windex;        /* bytes written since the last (re)start */
        uint8_t rindex;        /* bytes read since the last (re)start */
        i2c_write_cb on_write;
        i2c_read_cb on_read;
        void *ctx;
} i2c_slave_t;

void i2c_slave_init(avr_t *avr, i2c_slave_t *s, uint8_t addr, const char *name,
                    i2c_write_cb on_write, i2c_read_cb on_read, void *ctx);

/* ---- ADS1115 16-bit ADC, I2C 0x48 --------------------------------------- */

typedef struct {
        i2c_slave_t i2c;
        uint8_t pointer;
        uint16_t config;
        uint16_t conversion;
        uint16_t wbuf;
        avr_cycle_count_t done_cycle; /* conversion finishes at this cycle */
        uint32_t conversions;         /* statistics */
        float input_mv[4];            /* AIN0..AIN3 vs GND */
} ads1115_t;

void ads1115_init(avr_t *avr, ads1115_t *p, uint8_t addr);

/* ---- MLX90614 IR thermometer, SMBus 0x5A -------------------------------- */

typedef struct {
        i2c_slave_t i2c;
        uint8_t command;
        uint16_t value;
        float object_c;
        float ambient_c;
} mlx90614_t;

void mlx90614_init(avr_t *avr, mlx90614_t *p, uint8_t addr);
uint8_t smbus_crc8(const uint8_t *data, int len);

/* ---- MAX6675 thermocouple amplifier, bit-banged SPI ---------------------- */

typedef struct {
        avr_t *avr;
        avr_irq_t *irq;        /* own irqs: 0 = CS in, 1 = SCK in */
        avr_irq_t *so;         /* AVR pin driven by the part */
        uint16_t frame;
        int bit;
        uint8_t cs, sck;
        float temp_c;
        int open;              /* thermocouple disconnected */
        uint32_t reads;
} max6675_t;

void max6675_init(avr_t *avr, max6675_t *p, char cs_port, int cs_pin,
                  char sck_port, int sck_pin, char so_port, int so_pin);

/* ---- SSD1306 128x64 OLED, I2C ------------------------------------------ */

#define OLED_PAGES 8
#define OLED_COLUMNS 128

typedef struct {
        i2c_slave_t i2c;
        uint8_t vram[OLED_PAGES][OLED_COLUMNS];
        uint8_t control;        /* last control byte (Co, D/C#) */
        int expect_control;
        uint8_t cmd[8];         /* command being collected */
        int cmd_len, cmd_need;
        uint8_t page, column;
        uint8_t col_start, col_end, page_start, page_end;
        uint8_t addr_mode;      /* 0 horizontal, 1 vertical, 2 page */
        uint8_t contrast;
        uint8_t inverted, on, seg_remap, com_reverse;
        uint8_t start_line;
        int dirty;
        uint32_t unknown_cmds;
} ssd1306_t;

void ssd1306_init(avr_t *avr, ssd1306_t *p, uint8_t addr);

/* ---- uPD6232C VFD driver: 44-bit shift register + latch ------------------ */

#define VFD_BITS 44

typedef struct {
        avr_t *avr;
        avr_irq_t *irq;        /* own irqs: 0 = SI, 1 = SCK, 2 = LH */
        uint8_t si, sck, lh;
        uint8_t shift[64];
        int count;             /* bits held in shift[] */
        int clocks;            /* clocks since the last latch */
        uint8_t latched[VFD_BITS];
        int changed;
        uint32_t latches;
        uint32_t bad_frames;   /* latches after a clock count other than 44 */
} vfd6232_t;

void vfd6232_init(avr_t *avr, vfd6232_t *p, char si_port, int si_pin,
                  char sck_port, int sck_pin, char lh_port, int lh_pin);

#endif
