#define F_CPU 16000000UL

#include <avr/boot.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stddef.h>
#include <stdint.h>

#define LED_DDR             DDRD
#define LED_PORT            PORTD
#define LED_PIN             PIND
#define LED_BIT             PD7

#define BTN_DDR             DDRD
#define BTN_PORT            PORTD
#define BTN_PIN             PIND
#define BTN_BIT             PD4

#define M1_EN_DDR           DDRD
#define M1_EN_PORT          PORTD
#define M1_EN_BIT           PD5
#define M1_FWD_DDR          DDRB
#define M1_FWD_PORT         PORTB
#define M1_FWD_BIT          PB1
#define M1_FWD_OCR          OCR1A
#define M1_REV_DDR          DDRB
#define M1_REV_PORT         PORTB
#define M1_REV_BIT          PB3

#define M2_EN_DDR           DDRD
#define M2_EN_PORT          PORTD
#define M2_EN_BIT           PD6
#define M2_FWD_DDR          DDRB
#define M2_FWD_PORT         PORTB
#define M2_FWD_BIT          PB2
#define M2_FWD_OCR          OCR1B
#define M2_REV_DDR          DDRB
#define M2_REV_PORT         PORTB
#define M2_REV_BIT          PB4

#define ENC1_A_DDR          DDRD
#define ENC1_A_PORT         PORTD
#define ENC1_A_BIT          PD2
#define ENC1_B_DDR          DDRB
#define ENC1_B_PORT         PORTB
#define ENC1_B_BIT          PB0
#define ENC1_VECT           INT0_vect

#define ENC2_A_DDR          DDRD
#define ENC2_A_PORT         PORTD
#define ENC2_A_BIT          PD3
#define ENC2_B_DDR          DDRB
#define ENC2_B_PORT         PORTB
#define ENC2_B_BIT          PB5
#define ENC2_VECT           INT1_vect

#define ENC_EICRA_CFG       ((1U << ISC00) | (1U << ISC10))
#define ENC_EIFR_MASK       ((1U << INTF0) | (1U << INTF1))
#define ENC_EIMSK_MASK      ((1U << INT0)  | (1U << INT1))

#define ADC_CH_IR_LEFT      0U
#define ADC_CH_LIGHT        1U
#define ADC_CH_IR_MID       2U
#define ADC_CH_IR_RIGHT     3U
#define ADC_DIDR0_MASK      ((1U << ADC0D) | (1U << ADC1D) | (1U << ADC2D) | (1U << ADC3D))
#define ADC_REF_BITS        (1U << REFS0)
#define ADC_PRESCALER_BITS  ((1U << ADPS2) | (1U << ADPS1) | (1U << ADPS0))

#define TICK_OCR            249U
#define TICK_CS_BITS        (1U << CS22)
#define TICK_VECT           TIMER2_COMPA_vect

#define PWM_TOP               2000U
#define PWM_TCCRA_CFG         ((1U << COM1A1) | (1U << COM1B1) | (1U << WGM11))
#define PWM_TCCRB_CFG         ((1U << WGM13)  | (1U << CS10))

#define BTN_DEBOUNCE_MS       20U
#define DUTY_MIN              150U
#define DUTY_MAX              1000U
#define RUN_DUTY              1000U
#define LAUNCH_RAMP_MS        200U
#define WHEEL_CIRC_TENTHS_MM  2042UL
#define WHEEL_CPR             338UL
#define TARGET_DIST_MM        9250UL
#define COAST_DRIFT_THRESH    400
#define COAST_STOP_MS         250U
#define COAST_TIMEOUT_MS      2500U
#define LIGHT_AMBIENT_MS      200U
#define LIGHT_SAMPLE_MS       2U
#define LIGHT_DELTA           112U
#define LIGHT_CONFIRM         2U
#define LIGHT_EMA_SHIFT       6U
#define LINE_BG               973U
#define LINE_DARK             100U
#define LINE_LOST_SUM         250U
#define LINE_LOST_HOLD_TICKS  60U
#define CTRL_PERIOD_MS        5U
#define STEER_KP              70L
#define STEER_KD              170L
#define STEER_D_TAU_TICKS     8L
#define STEER_KI_DIV          10000L
#define STEER_I_MAX           60L
#define STEER_MAX             200L
#define STEER_SIGN            1L

#define UART_UBRR             16U
#define LOG_FLASH_ADDR        0x6000U
#define LOG_FLASH_PAGES       12U
#define LOG_MAGIC             0x544CU
#define LOG_PERIOD_MS         100U
#define LOG_MAX_SAMPLES       109U

typedef struct {
    uint16_t t_ms;
    uint16_t speed_mm_s;
    uint16_t enc1;
    uint16_t enc2;
    int16_t  line_pos;
    int16_t  pd_steer;
    uint16_t light;
} LogSample;

typedef struct {
    uint16_t  magic;
    uint16_t  count;
    LogSample samples[LOG_MAX_SAMPLES];
} LogStore;

static union {
    LogStore log;
    uint8_t  raw[LOG_FLASH_PAGES * SPM_PAGESIZE];
} log_mem;

typedef char log_store_size_check[(sizeof(LogStore) <= sizeof(log_mem.raw)) ? 1 : -1];

static volatile uint32_t g_ms;
static volatile uint32_t enc_edges[2];
static uint8_t adc_last_ch = 0xFFU;
static uint32_t log_prev_e0;
static uint32_t log_prev_e1;
static uint32_t log_last_ms;

ISR(TICK_VECT) {
    static uint16_t half_sec;

    g_ms++;
    if (++half_sec >= 500U) {
        half_sec = 0;
        LED_PIN = (1U << LED_BIT);
    }
}

ISR(ENC1_VECT) {
    enc_edges[0]++;
}

ISR(ENC2_VECT) {
    enc_edges[1]++;
}

static uint32_t millis(void) {
    uint8_t sreg = SREG;
    cli();
    uint32_t now = g_ms;
    SREG = sreg;
    return now;
}

static void timer2_init(void) {
    LED_PORT &= (uint8_t)~(1U << LED_BIT);
    LED_DDR  |= (uint8_t)(1U << LED_BIT);

    TCCR2A = (uint8_t)(1U << WGM21);
    OCR2A  = TICK_OCR;
    TCNT2  = 0U;
    TIFR2  = (uint8_t)(1U << OCF2A);
    TIMSK2 = (uint8_t)(1U << OCIE2A);
    TCCR2B = (uint8_t)TICK_CS_BITS;
}

static void button_init(void) {
    BTN_DDR  &= (uint8_t)~(1U << BTN_BIT);
    BTN_PORT |= (uint8_t)(1U << BTN_BIT);
}

static uint8_t button_down(void) {
    return (BTN_PIN & (1U << BTN_BIT)) == 0U;
}

static void button_wait_state(uint8_t down) {
    uint32_t stable_since = millis();

    while ((millis() - stable_since) < BTN_DEBOUNCE_MS) {
        if (button_down() != down) {
            stable_since = millis();
        }
    }
}

static void button_wait(void) {
    button_wait_state(1U);
    button_wait_state(0U);
}

static uint8_t button_held_at_boot(void) {
    uint32_t start = millis();

    while ((millis() - start) < BTN_DEBOUNCE_MS) {
        if (!button_down()) {
            return 0U;
        }
    }
    return 1U;
}

static void encoders_init(void) {
    ENC1_A_DDR  &= (uint8_t)~(1U << ENC1_A_BIT);
    ENC1_A_PORT |= (uint8_t)(1U << ENC1_A_BIT);
    ENC2_A_DDR  &= (uint8_t)~(1U << ENC2_A_BIT);
    ENC2_A_PORT |= (uint8_t)(1U << ENC2_A_BIT);

    ENC1_B_DDR  &= (uint8_t)~(1U << ENC1_B_BIT);
    ENC1_B_PORT |= (uint8_t)(1U << ENC1_B_BIT);
    ENC2_B_DDR  &= (uint8_t)~(1U << ENC2_B_BIT);
    ENC2_B_PORT |= (uint8_t)(1U << ENC2_B_BIT);

    EICRA = (uint8_t)ENC_EICRA_CFG;
    EIFR  = (uint8_t)ENC_EIFR_MASK;
    EIMSK = (uint8_t)ENC_EIMSK_MASK;
}

static void encoders_reset(void) {
    uint8_t sreg = SREG;
    cli();
    enc_edges[0] = 0UL;
    enc_edges[1] = 0UL;
    SREG = sreg;
}

static void encoders_read(uint32_t *e0, uint32_t *e1) {
    uint8_t sreg = SREG;
    cli();
    *e0 = enc_edges[0];
    *e1 = enc_edges[1];
    SREG = sreg;
}

static uint32_t distance_mm(void) {
    uint32_t e0;
    uint32_t e1;
    encoders_read(&e0, &e1);

    uint32_t avg_edges = (e0 + e1) >> 1;
    return (avg_edges * WHEEL_CIRC_TENTHS_MM) / (WHEEL_CPR * 10UL);
}

static void motors_init(void) {
    M1_EN_PORT  &= (uint8_t)~(1U << M1_EN_BIT);
    M1_EN_DDR   |= (uint8_t)(1U << M1_EN_BIT);
    M2_EN_PORT  &= (uint8_t)~(1U << M2_EN_BIT);
    M2_EN_DDR   |= (uint8_t)(1U << M2_EN_BIT);

    M1_FWD_PORT &= (uint8_t)~(1U << M1_FWD_BIT);
    M1_FWD_DDR  |= (uint8_t)(1U << M1_FWD_BIT);
    M2_FWD_PORT &= (uint8_t)~(1U << M2_FWD_BIT);
    M2_FWD_DDR  |= (uint8_t)(1U << M2_FWD_BIT);

    M1_REV_PORT &= (uint8_t)~(1U << M1_REV_BIT);
    M1_REV_DDR  |= (uint8_t)(1U << M1_REV_BIT);
    M2_REV_PORT &= (uint8_t)~(1U << M2_REV_BIT);
    M2_REV_DDR  |= (uint8_t)(1U << M2_REV_BIT);

    TCCR1A = 0U;
    TCCR1B = 0U;
    M1_FWD_OCR = 0U;
    M2_FWD_OCR = 0U;
    TCNT1  = 0U;
    ICR1   = PWM_TOP;
    TCCR1A = (uint8_t)PWM_TCCRA_CFG;
    TCCR1B = (uint8_t)PWM_TCCRB_CFG;

    /* Wait one PWM period so compare outputs settle before enabling drivers. */
    TIFR1 = (uint8_t)(1U << TOV1);
    while (!(TIFR1 & (1U << TOV1))) {
    }
}

static void motors_coast(void) {
    /* Pull EN LOW before zeroing PWM; 0% duty with EN HIGH actively brakes. */
    M1_EN_PORT &= (uint8_t)~(1U << M1_EN_BIT);
    M2_EN_PORT &= (uint8_t)~(1U << M2_EN_BIT);
    M1_FWD_OCR = 0U;
    M2_FWD_OCR = 0U;
}

static uint16_t clamp_duty(int32_t duty) {
    if (duty < (int32_t)DUTY_MIN) {
        return DUTY_MIN;
    }
    if (duty > (int32_t)DUTY_MAX) {
        return DUTY_MAX;
    }
    return (uint16_t)duty;
}

static void motors_drive(int32_t d1, int32_t d2) {
    M1_REV_PORT &= (uint8_t)~(1U << M1_REV_BIT);
    M2_REV_PORT &= (uint8_t)~(1U << M2_REV_BIT);

    M1_FWD_OCR = (uint16_t)(clamp_duty(d1) * 2U);
    M2_FWD_OCR = (uint16_t)(clamp_duty(d2) * 2U);

    M1_EN_PORT |= (uint8_t)(1U << M1_EN_BIT);
    M2_EN_PORT |= (uint8_t)(1U << M2_EN_BIT);
}

static void motors_nudge(int8_t dir) {
    /* Pulse only the outer motor at 100% duty so V_supply >= back-EMF (no reverse braking current). */
    M1_REV_PORT &= (uint8_t)~(1U << M1_REV_BIT);
    M2_REV_PORT &= (uint8_t)~(1U << M2_REV_BIT);

    if (dir > 0) {
        M2_EN_PORT &= (uint8_t)~(1U << M2_EN_BIT);
        M2_FWD_OCR = 0U;
        M1_FWD_OCR = PWM_TOP;
        M1_EN_PORT |= (uint8_t)(1U << M1_EN_BIT);
    } else {
        M1_EN_PORT &= (uint8_t)~(1U << M1_EN_BIT);
        M1_FWD_OCR = 0U;
        M2_FWD_OCR = PWM_TOP;
        M2_EN_PORT |= (uint8_t)(1U << M2_EN_BIT);
    }
}

static void adc_init(void) {
    DIDR0  = (uint8_t)ADC_DIDR0_MASK;
    ADMUX  = (uint8_t)ADC_REF_BITS;
    ADCSRA = (uint8_t)((1U << ADEN) | ADC_PRESCALER_BITS);
}

static uint16_t adc_convert(void) {
    ADCSRA |= (uint8_t)(1U << ADSC);
    while (ADCSRA & (1U << ADSC)) {
    }
    return ADC;
}

static uint16_t adc_read(uint8_t ch) {
    ch &= 0x07U;
    if (ch != adc_last_ch) {
        ADMUX = (uint8_t)(ADC_REF_BITS | ch);
        adc_last_ch = ch;
        (void)adc_convert();
    }
    return adc_convert();
}

static uint16_t ir_strength(uint16_t raw) {
    if (raw >= LINE_BG) {
        return 0U;
    }
    if (raw <= LINE_DARK) {
        return 1000U;
    }
    return (uint16_t)(((uint32_t)(LINE_BG - raw) * 1000UL) / (LINE_BG - LINE_DARK));
}

static uint8_t line_read(int16_t *pos) {
    uint16_t left  = ir_strength(adc_read(ADC_CH_IR_LEFT));
    uint16_t mid   = ir_strength(adc_read(ADC_CH_IR_MID));
    uint16_t right = ir_strength(adc_read(ADC_CH_IR_RIGHT));
    uint16_t sum   = left + mid + right;

    if (sum < LINE_LOST_SUM) {
        return 0U;
    }

    *pos = (int16_t)((((int32_t)right - (int32_t)left) * 1000L) / (int32_t)sum);
    return 1U;
}

static uint8_t wait_for_start_light(void) {
    uint32_t start = millis();
    uint32_t last_sample = start;
    uint32_t ambient_sum = 0UL;
    uint16_t sample_count = 0U;

    while ((millis() - start) < LIGHT_AMBIENT_MS) {
        if (button_down()) {
            button_wait_state(0U);
            return 0U;
        }
        uint32_t now = millis();
        if ((now - last_sample) >= LIGHT_SAMPLE_MS) {
            last_sample = now;
            ambient_sum += adc_read(ADC_CH_LIGHT);
            sample_count++;
        }
    }

    uint16_t ambient = sample_count ? (uint16_t)(ambient_sum / sample_count) : adc_read(ADC_CH_LIGHT);
    uint32_t base_acc = (uint32_t)ambient << LIGHT_EMA_SHIFT;
    uint8_t confirm = 0U;

    while (confirm < LIGHT_CONFIRM) {
        if (button_down()) {
            button_wait_state(0U);
            return 0U;
        }
        uint32_t now = millis();
        if ((now - last_sample) < LIGHT_SAMPLE_MS) {
            continue;
        }
        last_sample = now;

        uint16_t light = adc_read(ADC_CH_LIGHT);
        uint16_t baseline = (uint16_t)(base_acc >> LIGHT_EMA_SHIFT);

        if (light > (uint16_t)(baseline + LIGHT_DELTA)) {
            confirm++;
        } else {
            confirm = 0U;
            base_acc = base_acc - (base_acc >> LIGHT_EMA_SHIFT) + light;
        }
    }

    return 1U;
}

/* Runs from NRWW boot section so SPM can erase/write RWW flash without calling into RWW. */
static void __attribute__((section(".bootloader"), noinline))
flash_write_page(uint16_t addr, const uint8_t *buf) {
    uint8_t sreg = SREG;
    cli();

    eeprom_busy_wait();
    boot_page_erase(addr);
    boot_spm_busy_wait();

    for (uint16_t i = 0U; i < SPM_PAGESIZE; i += 2U) {
        uint16_t word = (uint16_t)buf[i] | ((uint16_t)buf[i + 1U] << 8);
        boot_page_fill(addr + i, word);
    }

    boot_page_write(addr);
    boot_spm_busy_wait();
    boot_rww_enable();

    SREG = sreg;
}

static void log_reset(uint32_t start) {
    log_mem.log.magic = LOG_MAGIC;
    log_mem.log.count = 0U;
    log_prev_e0 = 0UL;
    log_prev_e1 = 0UL;
    log_last_ms = start;
}

static void log_record(uint32_t now, uint32_t start, int16_t line_pos, int16_t pd_steer) {
    if (log_mem.log.count >= LOG_MAX_SAMPLES) {
        return;
    }
    if (log_mem.log.count != 0U && (now - log_last_ms) < LOG_PERIOD_MS) {
        return;
    }

    uint32_t e0;
    uint32_t e1;
    encoders_read(&e0, &e1);

    uint32_t dt = now - log_last_ms;
    uint16_t speed_mm_s = dt
        ? (uint16_t)((((e0 - log_prev_e0) + (e1 - log_prev_e1)) * WHEEL_CIRC_TENTHS_MM * 50UL)
                     / (WHEEL_CPR * dt))
        : 0U;

    LogSample *s = &log_mem.log.samples[log_mem.log.count++];
    s->t_ms       = (uint16_t)(now - start);
    s->speed_mm_s = speed_mm_s;
    s->enc1       = (uint16_t)e0;
    s->enc2       = (uint16_t)e1;
    s->line_pos   = line_pos;
    s->pd_steer   = pd_steer;
    s->light      = adc_read(ADC_CH_LIGHT);

    log_prev_e0 = e0;
    log_prev_e1 = e1;
    log_last_ms = now;
}

static void log_save_flash(void) {
    for (uint8_t p = 0U; p < LOG_FLASH_PAGES; p++) {
        uint16_t off = (uint16_t)p * SPM_PAGESIZE;
        flash_write_page(LOG_FLASH_ADDR + off, log_mem.raw + off);
    }
}

static void uart_init(void) {
    UCSR0A = (uint8_t)(1U << U2X0);
    UBRR0  = UART_UBRR;
    UCSR0B = (uint8_t)(1U << TXEN0);
    UCSR0C = (uint8_t)((1U << UCSZ01) | (1U << UCSZ00));
}

static void uart_putc(char c) {
    while (!(UCSR0A & (1U << UDRE0))) {
    }
    UDR0 = (uint8_t)c;
}

static void uart_puts(const char *s) {
    while (*s) {
        uart_putc(*s++);
    }
}

static void uart_put_i32(int32_t v) {
    char buf[10];
    uint8_t i = 0U;
    uint32_t u = (uint32_t)v;

    if (v < 0) {
        uart_putc('-');
        u = 0UL - u;
    }

    do {
        buf[i++] = (char)('0' + (u % 10UL));
        u /= 10UL;
    } while (u);

    while (i) {
        uart_putc(buf[--i]);
    }
}

static void log_dump_serial(void) {
    uint16_t magic = pgm_read_word(LOG_FLASH_ADDR + offsetof(LogStore, magic));
    uint16_t count = pgm_read_word(LOG_FLASH_ADDR + offsetof(LogStore, count));

    if (magic != LOG_MAGIC || count == 0U || count > LOG_MAX_SAMPLES) {
        uart_puts("no log data\r\n");
        return;
    }

    uart_puts("t_ms,speed_mm_s,enc1,enc2,line_pos,pd_steer,light\r\n");
    for (uint16_t i = 0U; i < count; i++) {
        LogSample s;
        memcpy_P(&s,
                 (const void *)(uint16_t)(LOG_FLASH_ADDR + offsetof(LogStore, samples) + i * sizeof(LogSample)),
                 sizeof(LogSample));
        uart_put_i32(s.t_ms);       uart_putc(',');
        uart_put_i32(s.speed_mm_s); uart_putc(',');
        uart_put_i32(s.enc1);       uart_putc(',');
        uart_put_i32(s.enc2);       uart_putc(',');
        uart_put_i32(s.line_pos);   uart_putc(',');
        uart_put_i32(s.pd_steer);   uart_putc(',');
        uart_put_i32(s.light);
        uart_puts("\r\n");
    }
}

static void data_dump_mode(void) {
    motors_coast();
    uart_init();
    button_wait_state(0U);

    while (1) {
        log_dump_serial();
        button_wait();
    }
}

static void run_drag_strip(void) {
    encoders_reset();

    uint32_t start = millis();
    uint32_t last_ctrl = start;
    int16_t pos = 0;
    int32_t pos_smooth_acc = 0L;
    int32_t steer_i_acc = 0L;
    uint8_t lost_ticks = 0U;
    uint8_t aborted = 0U;

    log_reset(start);
    log_record(start, start, 0, 0);

    while (1) {
        if (button_down()) {
            aborted = 1U;
            break;
        }

        uint32_t now = millis();
        if ((now - last_ctrl) < CTRL_PERIOD_MS) {
            continue;
        }
        last_ctrl = now;

        if (distance_mm() >= TARGET_DIST_MM) {
            break;
        }

        uint32_t elapsed = now - start;
        uint16_t base = RUN_DUTY;
        if (elapsed < LAUNCH_RAMP_MS) {
            base = (uint16_t)(DUTY_MIN + (((uint32_t)(RUN_DUTY - DUTY_MIN) * elapsed) / LAUNCH_RAMP_MS));
        }

        uint8_t seen = line_read(&pos);
        if (seen) {
            lost_ticks = 0U;
        } else if (lost_ticks < LINE_LOST_HOLD_TICKS) {
            lost_ticks++;
        } else {
            pos = (int16_t)((pos * 3) / 4);
        }

        int16_t pos_smooth = (int16_t)(pos_smooth_acc / STEER_D_TAU_TICKS);
        int16_t d_lead = (int16_t)(pos - pos_smooth);
        pos_smooth_acc += (int32_t)d_lead;

        if (seen && base >= RUN_DUTY) {
            steer_i_acc += (int32_t)pos;
            int32_t i_acc_max = STEER_I_MAX * STEER_KI_DIV;
            if (steer_i_acc > i_acc_max) {
                steer_i_acc = i_acc_max;
            } else if (steer_i_acc < -i_acc_max) {
                steer_i_acc = -i_acc_max;
            }
        }

        int32_t i_term = steer_i_acc / STEER_KI_DIV;
        int32_t steer = STEER_SIGN * (((STEER_KP * (int32_t)pos + STEER_KD * (int32_t)d_lead) / 1000L) + i_term);
        if (base < RUN_DUTY) {
            steer = (steer * (int32_t)base) / (int32_t)RUN_DUTY;
        }

        if (steer > STEER_MAX) {
            steer = STEER_MAX;
        } else if (steer < -STEER_MAX) {
            steer = -STEER_MAX;
        }

        int32_t d1 = (int32_t)base;
        int32_t d2 = (int32_t)base;
        if (steer > 0L) {
            d2 -= steer;
        } else {
            d1 += steer;
        }

        motors_drive(d1, d2);
        log_record(now, start, pos, (int16_t)steer);
    }

    motors_coast();

    if (!aborted) {
        uint32_t coast_start = millis();
        uint32_t last_move = coast_start;
        uint32_t prev_e0;
        uint32_t prev_e1;
        encoders_read(&prev_e0, &prev_e1);
        last_ctrl = coast_start;

        while (1) {
            if (button_down()) {
                aborted = 1U;
                break;
            }

            uint32_t now = millis();
            if ((now - last_ctrl) < CTRL_PERIOD_MS) {
                continue;
            }
            last_ctrl = now;

            uint32_t e0;
            uint32_t e1;
            encoders_read(&e0, &e1);
            if (e0 != prev_e0 || e1 != prev_e1) {
                prev_e0 = e0;
                prev_e1 = e1;
                last_move = now;
            }

            if ((now - last_move) >= COAST_STOP_MS || (now - coast_start) >= COAST_TIMEOUT_MS) {
                break;
            }

            int16_t coast_pos = 0;
            if (line_read(&coast_pos)) {
                if (coast_pos >= COAST_DRIFT_THRESH) {
                    motors_nudge((int8_t)STEER_SIGN);
                } else if (coast_pos <= -COAST_DRIFT_THRESH) {
                    motors_nudge((int8_t)-STEER_SIGN);
                } else {
                    motors_coast();
                }
            } else {
                motors_coast();
            }
            log_record(now, start, coast_pos, 0);
        }

        motors_coast();
    }

    if (log_mem.log.count > 0U) {
        log_save_flash();
    }
    if (aborted) {
        button_wait_state(0U);
    }
}

int main(void) {
    motors_init();
    button_init();
    adc_init();
    encoders_init();
    timer2_init();
    sei();

    if (button_held_at_boot()) {
        data_dump_mode();
    }

    while (1) {
        motors_coast();
        button_wait();

        if (!wait_for_start_light()) {
            continue;
        }

        run_drag_strip();
    }
}
