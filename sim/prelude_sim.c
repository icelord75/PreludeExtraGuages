/*
 * PreludeExtraGuages emulator core.
 *
 * Runs the unmodified firmware.elf on a simulated ATmega328P (simavr) with
 * virtual sensors, OLED and VFD attached. Talks over stdin/stdout:
 *
 *   stdin  - one command per line (see usage()).
 *   stdout - one JSON object per line, every object has "t" = sim time in ms.
 *
 * Exits when stdin reaches EOF, on "quit", or when the AVR stops.
 */
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <stdint.h>
#include <unistd.h>

#include "sim_avr.h"
#include "sim_elf.h"
#include "sim_gdb.h"
#include "avr_adc.h"
#include "avr_ioport.h"
#include "avr_twi.h"
#include "avr_uart.h"
#include "parts.h"

#define F_CPU 16000000UL

/* Nano pin map (see src/Gauges.cpp) */
#define PIN_MAX_SO 'D', 2
#define PIN_MAX_CS 'D', 3
#define PIN_MAX_SCK 'D', 4
#define PIN_ALARM 'D', 5
#define PIN_VFD_LH 'D', 6
#define PIN_VFD_SCK 'D', 7
#define PIN_VFD_SI 'B', 0
#define PIN_BUTTON 'B', 4
#define PIN_DIMMER 'B', 5

static avr_t *avr;
static ssd1306_t oled;
static ads1115_t ads;
static mlx90614_t mlx;
static max6675_t tc;
static vfd6232_t vfd;
static avr_irq_t *adc_irq;

static double speed = 1.0;            /* 0 = as fast as possible */
static struct timespec wall_ref;      /* wall time at sim_ref */
static avr_cycle_count_t sim_ref;
static avr_cycle_count_t wait_until;  /* "wait": do not read commands until this cycle */
static int eof_seen, quit;
static int alarm_level = -1;
static uint32_t alarm_edges;
static uint32_t twi_held;      /* polled TWI transfers held to bus speed */
static int oled_contrast = -1;
static double oled_period_ms = 33;   /* minimum sim time between OLED frames */
static avr_cycle_count_t oled_next;

static char uart_line[512];
static int uart_len;

static char inbuf[8192];
static int inlen;

static double sim_ms(void)
{
        return avr->cycle / (F_CPU / 1000.0);
}

static void emit(const char *fmt, ...)
{
        va_list ap;
        printf("{\"t\":%.1f,", sim_ms());
        va_start(ap, fmt);
        vprintf(fmt, ap);
        va_end(ap);
        printf("}\n");
        fflush(stdout);
}

/* ---- outputs ------------------------------------------------------------ */

static void uart_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        (void)param;
        char c = (char)value;
        if (c == '\r')
                return;
        if (c == '\n' || uart_len >= (int)sizeof(uart_line) - 1) {
                uart_line[uart_len] = 0;
                /* JSON-escape the line */
                char esc[sizeof(uart_line) * 6 + 1];
                int j = 0;
                for (int i = 0; i < uart_len; i++) {
                        unsigned char ch = (unsigned char)uart_line[i];
                        if (ch == '"' || ch == '\\') {
                                esc[j++] = '\\';
                                esc[j++] = (char)ch;
                        } else if (ch < 0x20 || ch >= 0x7f) {
                                j += sprintf(esc + j, "\\u%04x", ch);
                        } else {
                                esc[j++] = (char)ch;
                        }
                }
                esc[j] = 0;
                emit("\"uart\":\"%s\"", esc);
                uart_len = 0;
                if (c == '\n')
                        return;
        }
        uart_line[uart_len++] = c;
}

static void alarm_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        (void)param;
        int level = value ? 1 : 0;
        if (level != alarm_level) {
                if (alarm_level >= 0)
                        alarm_edges++;
                alarm_level = level;
                emit("\"alarm\":%d", level);
        }
}

static void emit_vfd(void)
{
        char bits[VFD_BITS + 1];
        for (int i = 0; i < VFD_BITS; i++)
                bits[i] = vfd.latched[i] ? '1' : '0';
        bits[VFD_BITS] = 0;
        emit("\"vfd\":\"%s\"", bits);
        vfd.changed = 0;
}

static void emit_oled(void)
{
        static const char hx[] = "0123456789abcdef";
        char hex[OLED_PAGES * OLED_COLUMNS * 2 + 1];
        int j = 0;
        for (int p = 0; p < OLED_PAGES; p++)
                for (int c = 0; c < OLED_COLUMNS; c++) {
                        hex[j++] = hx[oled.vram[p][c] >> 4];
                        hex[j++] = hx[oled.vram[p][c] & 15];
                }
        hex[j] = 0;
        emit("\"oled\":\"%s\",\"contrast\":%d,\"inverted\":%d,\"on\":%d,"
             "\"seg_remap\":%d,\"com_reverse\":%d",
             hex, oled.contrast, oled.inverted, oled.on, oled.seg_remap, oled.com_reverse);
        oled.dirty = 0;
        oled_contrast = oled.contrast;
}

static void emit_stats(void)
{
        static const unsigned sps[8] = {8, 16, 32, 64, 128, 250, 475, 860};
        emit("\"stats\":{\"ads_sps\":%u,\"twi_held\":%u,"
             "\"ads_conversions\":%u,\"tc_reads\":%u,\"vfd_latches\":%u,"
             "\"vfd_bad_frames\":%u,\"alarm_edges\":%u,\"oled_unknown_cmds\":%u}",
             sps[(ads.config >> 5) & 7], twi_held,
             ads.conversions, tc.reads, vfd.latches, vfd.bad_frames, alarm_edges,
             oled.unknown_cmds);
}

static void poll_outputs(void)
{
        if (vfd.changed)
                emit_vfd();
        if (avr->cycle >= oled_next &&
            (oled.dirty || oled.contrast != oled_contrast)) {
                emit_oled();
                oled_next = avr->cycle + (avr_cycle_count_t)(oled_period_ms * F_CPU / 1000.0);
        }
}

/* ---- simavr 1.6 TWI status fix ----------------------------------------
 *
 * Two simavr 1.6 bugs break code that polls the TWI registers (U8glib does,
 * Arduino Wire is interrupt driven and is not affected):
 *
 * 1. Writing TWCR with TWINT=1 does not clear the TWINT bit, so a polling
 *    loop sees "done" at once and reads a stale TWSR. We clear TWINT when a
 *    byte or an address goes out on the bus; simavr sets it again together
 *    with the new status, as the real TWI does.
 * 2. After SLA+W TWSR reads 0x28 (data sent, ACK) instead of 0x18 (address
 *    sent, ACK), because writing TWDR with the address marks its write
 *    latch. When the status that follows an SLA+W is set, 0x28/0x30 is
 *    rewritten to 0x18/0x20.
 *
 * simavr also ignores the bus speed: every byte takes 9 us (0 us for START
 * and, by the bug above, for SLA+W), while at 100 kHz a byte takes 90 us.
 * An OLED frame (~1100 bytes) would take ~10 ms instead of ~100 ms, and the
 * main loop would look much faster than on the car. For polled transfers
 * (TWIE = 0, U8glib) TWINT is held low until the real end of the transfer,
 * computed from TWBR: 9 bit times per byte, 1 bit time for START.
 * Interrupt-driven Wire transfers (a few bytes per loop) keep simavr's timing.
 */
#define M328P_TWSR 0xb9
#define M328P_TWBR 0xb8
#define M328P_TWCR 0xbc
#define TWINT_BIT 0x80
#define TWIE_BIT 0x01
static avr_cycle_count_t twi_begin_cycle; /* when the current byte went out */
static int twi_addr_phase;
static int twi_trace;
static uint32_t twi_status_fixes;

static void twi_sniff_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        (void)param;
        avr_twi_msg_irq_t v;
        v.u.v = value;
        if (twi_trace)
                fprintf(stderr, "twi  %9.2fms msg=%02x addr=%02x data=%02x\n",
                        sim_ms(), v.u.twi.msg, v.u.twi.addr, v.u.twi.data);
        if (v.u.twi.msg & TWI_COND_START)
                twi_addr_phase = !(v.u.twi.addr & 1); /* only SLA+W is affected */
        else if (v.u.twi.msg & (TWI_COND_WRITE | TWI_COND_READ | TWI_COND_STOP))
                twi_addr_phase = 0;
        /* a transfer is starting: TWINT must read 0 until its status is set */
        if (v.u.twi.msg & (TWI_COND_START | TWI_COND_WRITE | TWI_COND_READ)) {
                avr->data[M328P_TWCR] &= ~TWINT_BIT;
                twi_begin_cycle = avr->cycle;
        }
}

static avr_cycle_count_t twint_release(struct avr_t *a, avr_cycle_count_t when, void *param)
{
        (void)when;
        (void)param;
        a->data[M328P_TWCR] |= TWINT_BIT;
        return 0;
}

static avr_cycle_count_t twint_hold(struct avr_t *a, avr_cycle_count_t when, void *param)
{
        (void)when;
        a->data[M328P_TWCR] &= ~TWINT_BIT; /* simavr has just set it */
        avr_cycle_timer_register(a, (avr_cycle_count_t)(uintptr_t)param, twint_release, NULL);
        return 0;
}

/* Cycles of one SCL period: F_CPU / (16 + 2 * TWBR * 4^TWPS) per bit */
static avr_cycle_count_t twi_bit_cycles(void)
{
        unsigned prescale = 1u << (2 * (avr->data[M328P_TWSR] & 3));
        return 16 + 2u * avr->data[M328P_TWBR] * prescale;
}

static void twi_status_hook(struct avr_irq_t *irq, uint32_t value, void *param)
{
        (void)irq;
        (void)param;
        uint8_t st = value & 0xf8;
        if (twi_addr_phase && (st == 0x28 || st == 0x30)) {
                st = (st == 0x28) ? 0x18 : 0x20;
                avr->data[M328P_TWSR] = (avr->data[M328P_TWSR] & 0x07) | st;
                twi_status_fixes++;
        }
        twi_addr_phase = 0; /* the address phase ends with its status */

        /* bus timing for polled transfers; 0xf8 = no state (after STOP) */
        if (st != 0xf8 && !(avr->data[M328P_TWCR] & TWIE_BIT)) {
                int start = (st == 0x08 || st == 0x10);
                avr_cycle_count_t begin = start ? avr->cycle : twi_begin_cycle;
                avr_cycle_count_t end = begin + (start ? 1 : 9) * twi_bit_cycles();
                if (end > avr->cycle) {
                        avr_cycle_timer_register(avr, 0, twint_hold,
                                                 (void *)(uintptr_t)(end - avr->cycle));
                        twi_held++;
                }
        }
        if (twi_trace)
                fprintf(stderr, "twsr %9.2fms set=%02x now=%02x\n", sim_ms(),
                        (unsigned)value, avr->data[M328P_TWSR]);
}

/* Drive an input pin from outside. The pin is also registered as "external"
 * so that enabling the internal pull-up does not override our level. */
static void drive_input(char port, int pin, int level)
{
        static uint8_t ext_mask['Z'], ext_value['Z'];
        ext_mask[(int)port] |= (uint8_t)(1 << pin);
        if (level)
                ext_value[(int)port] |= (uint8_t)(1 << pin);
        else
                ext_value[(int)port] &= (uint8_t)~(1 << pin);
        avr_ioport_external_t e = {.name = port, .mask = ext_mask[(int)port],
                                   .value = ext_value[(int)port]};
        avr_ioctl(avr, AVR_IOCTL_IOPORT_SET_EXTERNAL(port), &e);
        avr_raise_irq(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ(port), pin), level);
}

/* ---- inputs ------------------------------------------------------------- */

static void reset_wall_ref(void)
{
        clock_gettime(CLOCK_MONOTONIC, &wall_ref);
        sim_ref = avr->cycle;
}

static void command(char *line)
{
        char cmd[32] = "";
        double a = 0, b = 0;
        int n = sscanf(line, "%31s %lf %lf", cmd, &a, &b);
        if (n < 1 || cmd[0] == '#')
                return;

        if (!strcmp(cmd, "adc") && n == 3 && a >= 0 && a <= 7) {
                avr_raise_irq(adc_irq + (int)a, (uint32_t)lround(b < 0 ? 0 : b));
        } else if (!strcmp(cmd, "ads") && n == 3 && a >= 0 && a <= 3) {
                ads.input_mv[(int)a] = (float)b;
        } else if (!strcmp(cmd, "mlx") && n >= 2) {
                mlx.object_c = (float)a;
                if (n == 3)
                        mlx.ambient_c = (float)b;
        } else if (!strcmp(cmd, "tc")) {
                if (strstr(line, "open")) {
                        tc.open = 1;
                } else if (n >= 2) {
                        tc.open = 0;
                        tc.temp_c = (float)a;
                }
        } else if (!strcmp(cmd, "btn") && n == 2) {
                drive_input(PIN_BUTTON, a ? 0 : 1); /* pressed = shorted to GND */
        } else if (!strcmp(cmd, "dim") && n == 2) {
                drive_input(PIN_DIMMER, a ? 1 : 0);
        } else if (!strcmp(cmd, "speed") && n == 2) {
                speed = a < 0 ? 0 : a;
                reset_wall_ref();
        } else if (!strcmp(cmd, "wait") && n == 2) {
                wait_until = avr->cycle + (avr_cycle_count_t)(a * F_CPU / 1000.0);
        } else if (!strcmp(cmd, "oled")) {
                emit_oled();
        } else if (!strcmp(cmd, "vfd")) {
                emit_vfd();
        } else if (!strcmp(cmd, "stats")) {
                emit_stats();
        } else if (!strcmp(cmd, "quit")) {
                quit = 1;
        } else {
                emit("\"error\":\"bad command\"");
        }
}

static void process_input(void)
{
        /* read whatever is available */
        if (!eof_seen && inlen < (int)sizeof(inbuf) - 1) {
                fd_set fds;
                struct timeval tv = {0, 0};
                FD_ZERO(&fds);
                FD_SET(0, &fds);
                if (select(1, &fds, NULL, NULL, &tv) > 0) {
                        ssize_t r = read(0, inbuf + inlen, sizeof(inbuf) - 1 - inlen);
                        if (r > 0)
                                inlen += (int)r;
                        else if (r == 0)
                                eof_seen = 1;
                }
        }
        /* a full buffer without a newline can never become a command: drop it */
        if (inlen == (int)sizeof(inbuf) - 1 && !memchr(inbuf, '\n', inlen)) {
                inlen = 0;
                emit("\"error\":\"command line too long\"");
        }
        /* run complete lines until a "wait" blocks us */
        while (avr->cycle >= wait_until && !quit) {
                char *nl = memchr(inbuf, '\n', inlen);
                if (!nl)
                        break;
                *nl = 0;
                command(inbuf);
                int used = (int)(nl - inbuf) + 1;
                memmove(inbuf, inbuf + used, inlen - used);
                inlen -= used;
        }
}

static void throttle(void)
{
        if (speed <= 0)
                return;
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        double wall = (now.tv_sec - wall_ref.tv_sec) + (now.tv_nsec - wall_ref.tv_nsec) / 1e9;
        double sim = (avr->cycle - sim_ref) / (double)F_CPU / speed;
        double ahead = sim - wall;
        if (ahead > 0.002) {
                struct timespec ts = {0, (long)(ahead * 1e9)};
                nanosleep(&ts, NULL);
        } else if (ahead < -0.25) {
                reset_wall_ref(); /* we are too slow; do not try to catch up */
        }
}

static void usage(const char *argv0)
{
        fprintf(stderr,
                "usage: %s [-s speed] [-g port] firmware.elf\n"
                "  -s speed   1 = real time (default), 0 = as fast as possible\n"
                "  -g port    start stopped and wait for avr-gdb on this port\n"
                "\n"
                "stdin commands:\n"
                "  adc <ch> <mV>     Nano analog input A<ch> (0..5000 mV)\n"
                "  ads <ch> <mV>     ADS1115 input AIN<ch>\n"
                "  mlx <obj> [amb]   MLX90614 object/ambient temperature, C\n"
                "  tc <C> | tc open  MAX6675 thermocouple temperature / open circuit\n"
                "  btn 0|1           mode button released/pressed\n"
                "  dim 0|1           dimmer line low/high\n"
                "  speed <x>         change speed\n"
                "  wait <ms>         run <ms> of sim time before the next command\n"
                "  oled | vfd | stats  print the current state\n"
                "  quit\n",
                argv0);
}

int main(int argc, char **argv)
{
        int gdb_port = 0, opt;
        while ((opt = getopt(argc, argv, "s:g:h")) != -1) {
                switch (opt) {
                case 's': speed = atof(optarg); break;
                case 'g': gdb_port = atoi(optarg); break;
                default: usage(argv[0]); return opt == 'h' ? 0 : 2;
                }
        }
        if (optind >= argc) {
                usage(argv[0]);
                return 2;
        }

        elf_firmware_t fw;
        memset(&fw, 0, sizeof(fw));
        if (elf_read_firmware(argv[optind], &fw) != 0) {
                fprintf(stderr, "cannot read %s\n", argv[optind]);
                return 1;
        }
        avr = avr_make_mcu_by_name("atmega328p");
        if (!avr) {
                fprintf(stderr, "simavr has no atmega328p\n");
                return 1;
        }
        avr_init(avr);
        avr->log = getenv("PRELUDE_SIM_LOG") ? atoi(getenv("PRELUDE_SIM_LOG")) : LOG_WARNING;
        fw.frequency = F_CPU;
        avr_load_firmware(avr, &fw);
        avr->frequency = F_CPU;
        avr->vcc = avr->avcc = avr->aref = 5000;

        /* UART0 -> stdout as JSON, without simavr's own console printing */
        uint32_t flags = 0;
        avr_ioctl(avr, AVR_IOCTL_UART_GET_FLAGS('0'), &flags);
        flags &= ~AVR_UART_FLAG_STDIO;
        avr_ioctl(avr, AVR_IOCTL_UART_SET_FLAGS('0'), &flags);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_UART_GETIRQ('0'), UART_IRQ_OUTPUT),
                                uart_hook, NULL);

        /* TWI: status fix and optional bus trace (PRELUDE_SIM_TWI_TRACE=1) */
        twi_trace = getenv("PRELUDE_SIM_TWI_TRACE") ? atoi(getenv("PRELUDE_SIM_TWI_TRACE")) : 0;
        avr_irq_t *sniff = avr_alloc_irq(&avr->irq_pool, 0, 1, NULL);
        avr_irq_register_notify(sniff, twi_sniff_hook, NULL);
        avr_connect_irq(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_OUTPUT), sniff);
        avr_irq_t *st = avr_alloc_irq(&avr->irq_pool, 0, 1, NULL);
        avr_irq_register_notify(st, twi_status_hook, NULL);
        avr_connect_irq(avr_io_getirq(avr, AVR_IOCTL_TWI_GETIRQ(0), TWI_IRQ_STATUS), st);

        /* parts */
        adc_irq = avr_io_getirq(avr, AVR_IOCTL_ADC_GETIRQ, 0);
        ssd1306_init(avr, &oled, 0x3c);
        ads1115_init(avr, &ads, 0x48);
        mlx90614_init(avr, &mlx, 0x5a);
        max6675_init(avr, &tc, PIN_MAX_CS, PIN_MAX_SCK, PIN_MAX_SO);
        vfd6232_init(avr, &vfd, PIN_VFD_SI, PIN_VFD_SCK, PIN_VFD_LH);
        avr_irq_register_notify(avr_io_getirq(avr, AVR_IOCTL_IOPORT_GETIRQ('D'), 5),
                                alarm_hook, NULL);
        drive_input(PIN_BUTTON, 1); /* released (pull-up) */
        drive_input(PIN_DIMMER, 0); /* lights off */

        if (gdb_port) {
                avr->gdb_port = gdb_port;
                avr->state = cpu_Stopped;
                avr_gdb_init(avr);
                fprintf(stderr, "waiting for avr-gdb on port %d\n", gdb_port);
        }

        emit("\"ready\":1,\"firmware\":\"%s\"", argv[optind]);
        reset_wall_ref();

        const avr_cycle_count_t slice = F_CPU / 1000; /* 1 ms of sim time */
        avr_cycle_count_t next_poll = 0;
        int state = cpu_Running;
        while (!quit) {
                state = avr_run(avr);
                if (state == cpu_Done || state == cpu_Crashed)
                        break;
                if (avr->cycle >= next_poll) {
                        next_poll = avr->cycle + slice;
                        poll_outputs();
                        process_input();
                        if (eof_seen && avr->cycle >= wait_until && !memchr(inbuf, '\n', inlen))
                                break;
                        throttle();
                }
        }
        poll_outputs();
        emit_stats();
        if (state == cpu_Crashed)
                emit("\"error\":\"avr crashed\"");
        avr_terminate(avr);
        return state == cpu_Crashed ? 1 : 0;
}
