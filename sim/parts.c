/*
 * Virtual parts for the PreludeExtraGuages emulator (simavr).
 */
#include <math.h>
#include <string.h>
#include "parts.h"
#include "avr_twi.h"
#include "avr_ioport.h"
#include "sim_time.h"

static avr_irq_t *port_irq(avr_t *avr, char port, int pin)
{
        return avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), pin);
}

/* ======================================================================== */
/* Generic I2C slave                                                         */
/* ======================================================================== */

static void i2c_slave_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        i2c_slave_t *s = (i2c_slave_t *)param;
        avr_twi_msg_irq_t v;
        v.u.v = value;


        if (v.u.twi.msg & TWI_COND_STOP)
                s->selected = 0;

        if (v.u.twi.msg & TWI_COND_START) {
                s->selected = 0;
                s->windex = 0;
                s->rindex = 0;
                if ((v.u.twi.addr >> 1) == s->addr) {
                        s->selected = v.u.twi.addr;
                        avr_raise_irq(s->irq + TWI_IRQ_INPUT,
                                      avr_twi_irq_msg(TWI_COND_ACK, s->selected, 1));
                }
        }

        if (!s->selected)
                return;

        if (v.u.twi.msg & TWI_COND_WRITE) {
                avr_raise_irq(s->irq + TWI_IRQ_INPUT,
                              avr_twi_irq_msg(TWI_COND_ACK, s->selected, 1));
                if (s->on_write)
                        s->on_write(s, s->windex, v.u.twi.data);
                s->windex++;
        }
        if (v.u.twi.msg & TWI_COND_READ) {
                uint8_t data = s->on_read ? s->on_read(s, s->rindex) : 0xff;
                s->rindex++;
                avr_raise_irq(s->irq + TWI_IRQ_INPUT,
                              avr_twi_irq_msg(TWI_COND_READ, s->selected, data));
        }
}

void i2c_slave_init(avr_t *avr, i2c_slave_t *s, uint8_t addr, const char *name,
                    i2c_write_cb on_write, i2c_read_cb on_read, void *ctx)
{
        (void)name;
        memset(s, 0, sizeof(*s));
        s->avr = avr;
        s->addr = addr;
        s->on_write = on_write;
        s->on_read = on_read;
        s->ctx = ctx;
        s->irq = avr_alloc_irq(&avr->irq_pool, 0, TWI_IRQ_COUNT, NULL);
        avr_irq_register_notify(s->irq + TWI_IRQ_OUTPUT, i2c_slave_hook, s);
        avr_connect_irq(s->irq + TWI_IRQ_INPUT,
                        avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_INPUT));
        avr_connect_irq(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT),
                        s->irq + TWI_IRQ_OUTPUT);
}

/* ======================================================================== */
/* ADS1115                                                                   */
/* ======================================================================== */

#define ADS_REG_CONVERSION 0
#define ADS_REG_CONFIG 1
#define ADS_CFG_OS 0x8000
#define ADS_CFG_MODE_SINGLE 0x0100

static const uint16_t ads_sps[8] = {8, 16, 32, 64, 128, 250, 475, 860};
static const float ads_fs_mv[8] = {6144, 4096, 2048, 1024, 512, 256, 256, 256};

static uint16_t ads1115_convert(ads1115_t *p)
{
        unsigned mux = (p->config >> 12) & 7;
        float mv;
        switch (mux) {
        case 0: mv = p->input_mv[0] - p->input_mv[1]; break;
        case 1: mv = p->input_mv[0] - p->input_mv[3]; break;
        case 2: mv = p->input_mv[1] - p->input_mv[3]; break;
        case 3: mv = p->input_mv[2] - p->input_mv[3]; break;
        default: mv = p->input_mv[mux - 4]; break;
        }
        float fs = ads_fs_mv[(p->config >> 9) & 7];
        long code = lroundf(mv / fs * 32768.0f);
        if (code > 32767)
                code = 32767;
        if (code < -32768)
                code = -32768;
        return (uint16_t)(int16_t)code;
}

static int ads1115_busy(ads1115_t *p)
{
        return p->i2c.avr->cycle < p->done_cycle;
}

static void ads1115_write_reg(ads1115_t *p, uint8_t reg, uint16_t v)
{
        if (reg != ADS_REG_CONFIG)
                return; /* thresholds are not modelled */
        p->config = v & ~ADS_CFG_OS;
        int single = v & ADS_CFG_MODE_SINGLE;
        if (!single || (v & ADS_CFG_OS)) {
                avr_t *avr = p->i2c.avr;
                p->conversion = ads1115_convert(p);
                p->done_cycle = avr->cycle + avr->frequency / ads_sps[(v >> 5) & 7];
                p->conversions++;
        }
}

static void ads1115_on_write(i2c_slave_t *s, uint8_t index, uint8_t byte)
{
        ads1115_t *p = (ads1115_t *)s->ctx;
        if (index == 0)
                p->pointer = byte & 3;
        else if (index == 1)
                p->wbuf = (uint16_t)byte << 8;
        else if (index == 2)
                ads1115_write_reg(p, p->pointer, p->wbuf | byte);
}

static uint8_t ads1115_on_read(i2c_slave_t *s, uint8_t index)
{
        ads1115_t *p = (ads1115_t *)s->ctx;
        uint16_t v;
        if (p->pointer == ADS_REG_CONFIG) {
                v = p->config;
                if (!ads1115_busy(p))
                        v |= ADS_CFG_OS; /* 1 = no conversion in progress */
        } else if (p->pointer == ADS_REG_CONVERSION) {
                if (!(p->config & ADS_CFG_MODE_SINGLE)) /* continuous */
                        p->conversion = ads1115_convert(p);
                v = p->conversion;
        } else {
                v = (p->pointer == 2) ? 0x8000 : 0x7fff; /* lo/hi thresholds */
        }
        return (index & 1) ? (v & 0xff) : (v >> 8);
}

void ads1115_init(avr_t *avr, ads1115_t *p, uint8_t addr)
{
        memset(p, 0, sizeof(*p));
        p->config = 0x8583 & ~ADS_CFG_OS; /* power-up default */
        i2c_slave_init(avr, &p->i2c, addr, "ads1115", ads1115_on_write, ads1115_on_read, p);
}

/* ======================================================================== */
/* MLX90614                                                                  */
/* ======================================================================== */

uint8_t smbus_crc8(const uint8_t *data, int len)
{
        uint8_t crc = 0;
        while (len--) {
                crc ^= *data++;
                for (int i = 0; i < 8; i++)
                        crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
        return crc;
}

static uint16_t mlx_raw(float c)
{
        float raw = (c + 273.15f) / 0.02f;
        if (raw < 0)
                raw = 0;
        if (raw > 0x7fff)
                raw = 0x7fff;
        return (uint16_t)lroundf(raw);
}

static void mlx90614_on_write(i2c_slave_t *s, uint8_t index, uint8_t byte)
{
        mlx90614_t *p = (mlx90614_t *)s->ctx;
        if (index == 0)
                p->command = byte;
}

static uint8_t mlx90614_on_read(i2c_slave_t *s, uint8_t index)
{
        mlx90614_t *p = (mlx90614_t *)s->ctx;
        if (index == 0) {
                switch (p->command) {
                case 0x06: p->value = mlx_raw(p->ambient_c); break;
                case 0x07: p->value = mlx_raw(p->object_c); break;
                case 0x24: p->value = 0xffff; break; /* emissivity 1.0 */
                default: p->value = 0; break;
                }
        }
        if (index == 0)
                return p->value & 0xff;
        if (index == 1)
                return p->value >> 8;
        uint8_t buf[5] = {(uint8_t)(s->addr << 1), p->command, (uint8_t)((s->addr << 1) | 1),
                          (uint8_t)(p->value & 0xff), (uint8_t)(p->value >> 8)};
        return smbus_crc8(buf, 5);
}

void mlx90614_init(avr_t *avr, mlx90614_t *p, uint8_t addr)
{
        memset(p, 0, sizeof(*p));
        p->object_c = 25;
        p->ambient_c = 25;
        i2c_slave_init(avr, &p->i2c, addr, "mlx90614", mlx90614_on_write, mlx90614_on_read, p);
}

/* ======================================================================== */
/* MAX6675                                                                   */
/* ======================================================================== */

static void max6675_out(max6675_t *p)
{
        int level = (p->bit >= 0) ? (p->frame >> p->bit) & 1 : 0;
        avr_raise_irq(p->so, level);
}

static void max6675_cs_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        max6675_t *p = (max6675_t *)param;
        uint8_t cs = value ? 1 : 0;
        if (p->cs && !cs) { /* falling edge: present a new frame, D15 first */
                float t = p->temp_c;
                if (t < 0)
                        t = 0;
                if (t > 1023.75f)
                        t = 1023.75f;
                uint16_t counts = (uint16_t)(t * 4.0f); /* 0.25 C per count */
                p->frame = p->open ? 0x0004 : (uint16_t)(counts << 3);
                p->bit = 15;
                p->reads++;
                max6675_out(p);
        }
        p->cs = cs;
}

static void max6675_sck_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        max6675_t *p = (max6675_t *)param;
        uint8_t sck = value ? 1 : 0;
        /* The driver reads SO while SCK is low, so move to the next bit
         * after each rising edge. */
        if (!p->cs && !p->sck && sck) {
                p->bit--;
                max6675_out(p);
        }
        p->sck = sck;
}

void max6675_init(avr_t *avr, max6675_t *p, char cs_port, int cs_pin,
                  char sck_port, int sck_pin, char so_port, int so_pin)
{
        memset(p, 0, sizeof(*p));
        p->avr = avr;
        p->cs = 1;
        p->bit = -1;
        p->temp_c = 20;
        p->irq = avr_alloc_irq(&avr->irq_pool, 0, 2, NULL);
        p->so = port_irq(avr, so_port, so_pin);
        avr_irq_register_notify(p->irq + 0, max6675_cs_hook, p);
        avr_irq_register_notify(p->irq + 1, max6675_sck_hook, p);
        avr_connect_irq(port_irq(avr, cs_port, cs_pin), p->irq + 0);
        avr_connect_irq(port_irq(avr, sck_port, sck_pin), p->irq + 1);
}

/* ======================================================================== */
/* uPD6232C VFD driver                                                       */
/* ======================================================================== */

static void vfd_si_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        ((vfd6232_t *)param)->si = value ? 1 : 0;
}

static void vfd_sck_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        vfd6232_t *p = (vfd6232_t *)param;
        uint8_t sck = value ? 1 : 0;
        if (!p->sck && sck) { /* data is shifted in on the rising edge */
                if (p->count == (int)sizeof(p->shift)) { /* keep the newest bits */
                        memmove(p->shift, p->shift + 1, sizeof(p->shift) - 1);
                        p->count--;
                }
                p->shift[p->count++] = p->si;
                p->clocks++;
        }
        p->sck = sck;
}

static void vfd_lh_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        vfd6232_t *p = (vfd6232_t *)param;
        uint8_t lh = value ? 1 : 0;
        if (!p->lh && lh) { /* latch on the rising edge */
                /* Like the real shift register, the last 44 clocked bits are
                 * what gets latched; extra leading bits fall off the end. */
                if (p->count >= VFD_BITS) {
                        const uint8_t *bits = p->shift + p->count - VFD_BITS;
                        if (memcmp(p->latched, bits, VFD_BITS)) {
                                memcpy(p->latched, bits, VFD_BITS);
                                p->changed = 1;
                        }
                }
                if (p->clocks != VFD_BITS)
                        p->bad_frames++;
                p->latches++;
                p->count = 0;
                p->clocks = 0;
        }
        p->lh = lh;
}

void vfd6232_init(avr_t *avr, vfd6232_t *p, char si_port, int si_pin,
                  char sck_port, int sck_pin, char lh_port, int lh_pin)
{
        memset(p, 0, sizeof(*p));
        p->avr = avr;
        p->irq = avr_alloc_irq(&avr->irq_pool, 0, 3, NULL);
        avr_irq_register_notify(p->irq + 0, vfd_si_hook, p);
        avr_irq_register_notify(p->irq + 1, vfd_sck_hook, p);
        avr_irq_register_notify(p->irq + 2, vfd_lh_hook, p);
        avr_connect_irq(port_irq(avr, si_port, si_pin), p->irq + 0);
        avr_connect_irq(port_irq(avr, sck_port, sck_pin), p->irq + 1);
        avr_connect_irq(port_irq(avr, lh_port, lh_pin), p->irq + 2);
}

/* ======================================================================== */
/* SSD1306                                                                   */
/* ======================================================================== */

/* Number of argument bytes that follow each multi-byte command */
static int ssd1306_args(uint8_t c)
{
        switch (c) {
        case 0x81: case 0x20: case 0xa8: case 0xd3: case 0xd5:
        case 0xd9: case 0xda: case 0xdb: case 0x8d:
                return 1;
        case 0x21: case 0x22: case 0xa3:
                return 2;
        case 0x29: case 0x2a:
                return 5;
        case 0x26: case 0x27:
                return 6;
        default:
                return 0;
        }
}

static void ssd1306_exec(ssd1306_t *p)
{
        uint8_t c = p->cmd[0];
        if (c <= 0x0f) {
                p->column = (p->column & 0xf0) | c;
        } else if (c >= 0x10 && c <= 0x1f) {
                p->column = (uint8_t)((p->column & 0x0f) | ((c & 0x0f) << 4));
        } else if (c >= 0x40 && c <= 0x7f) {
                p->start_line = c & 0x3f;
        } else if (c >= 0xb0 && c <= 0xb7) {
                p->page = c & 7;
        } else {
                switch (c) {
                case 0x81: p->contrast = p->cmd[1]; break;
                case 0x20: p->addr_mode = p->cmd[1] & 3; break;
                case 0x21:
                        p->col_start = p->cmd[1] & 0x7f;
                        p->col_end = p->cmd[2] & 0x7f;
                        p->column = p->col_start;
                        break;
                case 0x22:
                        p->page_start = p->cmd[1] & 7;
                        p->page_end = p->cmd[2] & 7;
                        p->page = p->page_start;
                        break;
                case 0xa0: p->seg_remap = 0; break;
                case 0xa1: p->seg_remap = 1; break;
                case 0xa6: p->inverted = 0; break;
                case 0xa7: p->inverted = 1; break;
                case 0xae: p->on = 0; break;
                case 0xaf: p->on = 1; break;
                case 0xc0: p->com_reverse = 0; break;
                case 0xc8: p->com_reverse = 1; break;
                case 0xa4: case 0xa5: case 0xe3: case 0x2e: case 0x2f:
                case 0xa8: case 0xd3: case 0xd5: case 0xd9: case 0xda:
                case 0xdb: case 0x8d: case 0x26: case 0x27: case 0x29:
                case 0x2a: case 0xa3:
                        break; /* accepted, no effect on the picture here */
                default:
                        p->unknown_cmds++;
                        break;
                }
        }
        p->dirty = 1;
}

static void ssd1306_data(ssd1306_t *p, uint8_t byte)
{
        p->vram[p->page & 7][p->column & 0x7f] = byte;
        p->dirty = 1;
        switch (p->addr_mode) {
        case 2: /* page: column wraps inside the page */
                p->column = (p->column + 1) & 0x7f;
                break;
        case 0: /* horizontal */
                if (p->column >= p->col_end) {
                        p->column = p->col_start;
                        p->page = (p->page >= p->page_end) ? p->page_start : p->page + 1;
                } else {
                        p->column++;
                }
                break;
        default: /* vertical */
                if (p->page >= p->page_end) {
                        p->page = p->page_start;
                        p->column = (p->column >= p->col_end) ? p->col_start : p->column + 1;
                } else {
                        p->page++;
                }
                break;
        }
}

static void ssd1306_on_write(i2c_slave_t *s, uint8_t index, uint8_t byte)
{
        ssd1306_t *p = (ssd1306_t *)s->ctx;
        if (index == 0)
                p->expect_control = 1;
        if (p->expect_control) {
                p->control = byte;
                p->expect_control = 0;
                return;
        }
        if (p->control & 0x80) /* Co = 1: one byte, then a new control byte */
                p->expect_control = 1;
        if (p->control & 0x40) {
                ssd1306_data(p, byte);
                return;
        }
        if (p->cmd_len == 0)
                p->cmd_need = 1 + ssd1306_args(byte);
        p->cmd[p->cmd_len++] = byte;
        if (p->cmd_len >= p->cmd_need) {
                ssd1306_exec(p);
                p->cmd_len = 0;
        }
}

void ssd1306_init(avr_t *avr, ssd1306_t *p, uint8_t addr)
{
        memset(p, 0, sizeof(*p));
        p->addr_mode = 2;    /* reset defaults from the datasheet */
        p->col_end = 127;
        p->page_end = 7;
        p->contrast = 0x7f;
        i2c_slave_init(avr, &p->i2c, addr, "ssd1306", ssd1306_on_write, NULL, p);
}
