/*
<<<<<<< HEAD
 * ============================================================
 * TACHYON - MOTOR + ENCODER CHARACTERISATION TEST
 *           2x BTS7960 (IBT-2) driver, 2x JGA25-371 500 rpm
 *
 * !! LIFT THE WHEELS OFF THE GROUND BEFORE STARTING !!
 * !! Press the button at any time while a motor runs to STOP !!
 * !! Put a fuse (5-10 A) in the battery + lead !!
 *
 * Goal: measure the numbers the race firmware needs to get the
 * most out of each motor, and check the drivers and encoders
 * on the way:
 *   - encoder counts per wheel turn, direction sign, noise
 *   - best PWM frequency for this driver + motor
 *   - deadband: duty where the wheel starts / keeps turning
 *   - duty -> speed curve, with a straight-line fit for
 *     feed-forward control
 *   - launch: 0 -> 100% step response (t63, t90, peak current,
 *     acceleration), coast-down time
 *   - both motors together: speed matching (trim), supply sag,
 *     launch sync, brown-out
 * Everything is measured with the wheels in the air (no load).
 * Speeds are the motor's no-load ceiling; times are the best
 * case. On the ground they will be slower.
 *
 * Board: ATmega328P, 16 MHz crystal, plain C (avr-libc only).
 * Build + flash: make flash T=test_motors   (firmware/Makefile)
 * Output: serial monitor at 115200 baud (make monitor).
 * Plain C, no Arduino or third-party libraries.
 *
 * Wiring (docs/pinout.tex, firmware v3)
 *   M1 IBT-2: RPWM D9 (OC1A)  LPWM D11  R_EN+L_EN D5  R_IS A4
 *   M2 IBT-2: RPWM D10 (OC1B) LPWM D12  R_EN+L_EN D6  R_IS A5
 *   M1 encoder: A (C1) D2 (INT0), B (C2) D8
 *   M2 encoder: A (C1) D3 (INT1), B (C2) D13 (1 k series)
 *   Encoder VCC / GND -> 5 V / GND
 *   Button: D4 to GND (internal pull-up)
 *   D7: 1 Hz blinking LED (project requirement)
 *   R_IS: 1 k to GND on each board (current sense)
 *   10 k pull-downs on RPWM, LPWM and EN of both boards
 *
 * How the driver is used
 *   EN HIGH + RPWM = PWM, LPWM LOW: forward, drive / brake PWM
 *   (in the off part of each period both low-side switches are
 *   on, so speed follows duty closely).
 *   Stop = EN LOW: bridge off, motor coasts. The test never
 *   brakes hard (EN HIGH, RPWM = LPWM): that shock-loads the
 *   gearbox. LPWM is held LOW all the time.
 *
 * Sequence
 *   Boot: drivers off, encoders must be silent.
 *   Press the button, then:
 *    1. Encoder noise, drivers off (2 s)
 *    2. Hand turn: you turn each wheel 5 turns forward
 *       -> counts per wheel turn, gear ratio, direction sign,
 *          channel B working, encoders not swapped
 *    3. Current sense zero (IS offset, resistor present)
 *    4. Spin check each motor at 30%: turns, turns FORWARD,
 *       right encoder answers. A motor that fails is skipped.
 *    5. PWM frequency: 500 Hz .. 20 kHz, picks the best
 *   Each motor:
 *    6. Deadband: start duty and keep-turning duty
 *    7. Speed sweep 10..100% + straight-line fit
 *    8. Launch 0 -> 100% (1 s log, 5 ms steps, CSV) + coast
 *   Both motors:
 *    9. Matching at 60% and 100% together -> trim, supply sag
 *   10. Dual launch: sync between the wheels, brown-out
 *   11. Summary: #defines to copy into the race firmware
 *
 * The CSV blocks can be pasted into a spreadsheet. Save the
 * whole log in data/tests/.
 * ============================================================
=======
 * TACHYON - SINGLE MOTOR TEST
 *
 * !! Lift the wheel off the ground before powering up !!
 *
 * Arduino Uno / ATmega328P @ 16 MHz. Results on serial, 115200 baud.
 *
 * Wiring (Uno pin / port / bare TQFP-32 pin)
 *   D9 / PB1 / pin 13 -> base resistor of the motor driver NPN
 *   D2 / PD2 / pin 32 <- encoder C1 (phase A)
 *   D3 / PD3 / pin 1  <- encoder C2 (phase B)
 *   D4 / PD4 / pin 2  <- start button, other side to GND
 *   D7 / PD7 / pin 11 -> LED + 220R to GND: on while the test runs
 *   Encoder VCC / GND -> 5 V / GND
 *
 * The NPN + MOSFET driver inverts: pin HIGH = motor OFF.
 *
 * What it does (after the button is pressed and released)
 *   1. Motor off: the wheel must stay still.
 *   2. PWM 25 / 50 / 75 / 100 %: prints the speed at each step,
 *      checks C2 counts the same as C1 and which way it turns.
 *   3. Motor off again: the wheel must coast to a stop.
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
<<<<<<< HEAD
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <stdint.h>
=======
#include <util/delay.h>
#include <stdio.h>
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827

#define ENC_PPR 11UL    /* encoder pulses per motor-shaft revolution */

static volatile uint32_t pulses_a = 0;      /* C1 rising edges */
static volatile uint32_t pulses_b = 0;      /* C2 rising edges */
static volatile uint32_t b_high_at_a = 0;   /* C1 rose while C2 was high */

<<<<<<< HEAD
/* Motor + wheel. The 500 rpm JGA25-371 is sold as 1:9.6 or 1:10.
 * Step 2 measures the real ratio, so this is only a starting
 * value and a sanity check. */
#define RATED_RPM           500.0f   /* wheel rpm at 12 V, no load */
#define RATED_V             12.0f
#define ENC_PPR             11       /* channel A pulses per MOTOR turn */
#define GEAR_RATIO          10.0f
#define WHEEL_D_MM          65.0f    /* with tyre (rim alone: 50 mm) */
#define RIM_D_MM            50.0f

/* +1 or -1: makes a FORWARD wheel turn count up. The motors are
 * mirrored, so one of them usually needs -1. Step 2 finds the
 * right value and prints it; this run uses the fix at once. */
#define ENC_SIGN_M1         1
#define ENC_SIGN_M2         1

/* Hand-turn step: full wheel turns you make by hand. */
#define HAND_TURNS          5

/* Two encoder edges closer than this count as a glitch. At the
 * rated speed real edges are ~545 us apart. */
#define ENC_GLITCH_US       40UL

/* A wheel counts as stopped after this long without an edge. */
#define STOP_GAP_MS         150UL
#define STOP_WAIT_MS        5000UL

/* Stall guard: driven at >= STALL_DUTY with no encoder edge for
 * STALL_MS -> everything off. Duty is in 0.1% (1000 = 100%). */
#define STALL_DUTY          450
#define STALL_MS            500UL

/* Current sense: BTS7960 IS current = load current / IS_RATIO
 * (datasheet typ. 8500, real parts +-20%), into IS_R_OHM. */
#define IS_R_OHM            1000.0f
#define IS_RATIO            8500.0f
#define MA_PER_COUNT        ((5000.0f / 1024.0f) / IS_R_OHM * IS_RATIO)
/* = ~41.5 mA per count: no-load currents are only a few counts,
 * so treat readings under ~300 mA as rough. */

/* Over-current guard, filtered battery current per motor (mA).
 * Wheels in the air: anything near this is a short or a jam. */
#define I_TRIP_MA           8000.0f

/* BTS7960 fault (over-temperature, short): IS is pulled to
 * ~4.5 mA -> ~4.5 V on 1 k, but only while RPWM is HIGH. 600
 * counts (~2.9 V) is far above any real load (8 A = ~190) and
 * well below the fault level even with AVcc at 5.2 V. Hits are
 * counted at any duty; the count is cleared after
 * IS_FAULT_GAP_MS with no hit. */
#define IS_FAULT_ADC        600
#define IS_FAULT_TRIP       200
#define IS_FAULT_GAP_MS     50UL

/* Ramp used everywhere except the launch tests:
 * RAMP_STEP per RAMP_MS -> 0 to 100% in 100 ms. */
#define RAMP_STEP           20
#define RAMP_MS             2

/* Deadband search never goes above this (40%). Keep it below
 * STALL_DUTY so the stall guard does not fire during the search. */
#define DEADBAND_MAX        400

/* Launch log: LOG_N samples, LOG_MS apart (200 x 5 ms = 1 s).
 * 2 motors x 2 bytes x LOG_N = 800 bytes of the 2 KB RAM. */
#define LOG_N               200
#define LOG_MS              5
#define LOG_SMOOTH          4        /* samples averaged for speed */

#define M1      0
#define M2      1

/* Wheel circumference in metres */
#define WHEEL_C_M           (3.14159265f * WHEEL_D_MM / 1000.0f)


/* ============================================================
 * 1 MS TICK + 1 HZ LED (Timer2 CTC, toggles D7 every 500 ms)
 * ============================================================ */

static volatile uint32_t ms_ticks = 0;

static void timer2_init(void)
=======
ISR(INT0_vect)
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827
{
    pulses_a++;

    /* Phase order: C2 already high when C1 rises = C2 leads */
    if (PIND & (1 << PD3))
    {
        b_high_at_a++;
    }
}

ISR(INT1_vect)
{
    pulses_b++;
}


/* ---------- serial (printf goes here) ---------- */

static int uart_putchar(char c, FILE *stream)
{
    if (c == '\n')
    {
        uart_putchar('\r', stream);
    }

    while (!(UCSR0A & (1 << UDRE0)))
    {
        /* wait */
    }

    UDR0 = c;
    return 0;
}

static FILE uart_out = FDEV_SETUP_STREAM(uart_putchar, NULL, _FDEV_SETUP_WRITE);

static void uart_init(void)
{
    /* 16 MHz / (8 * (16 + 1)) = 117647 baud, close enough to 115200 */
    UCSR0A = (1 << U2X0);
    UBRR0 = 16;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);

    stdout = &uart_out;
}


/* ---------- motor (Timer1 PWM on D9) ---------- */

static void motor_init(void)
{
    PORTB |= (1 << PB1);    /* HIGH = off, set BEFORE it becomes an output */
    DDRB |= (1 << PB1);

    /* 8-bit phase-correct PWM, 16 MHz / 64 / 510 = 490 Hz.
     * Inverted output, so OCR1A is the motor duty: 0 = off, 255 = full. */
    OCR1A = 0;
    TCCR1A = (1 << COM1A1) | (1 << COM1A0) | (1 << WGM10);
    TCCR1B = (1 << CS11) | (1 << CS10);
}

<<<<<<< HEAD
static void print_i32(int32_t v)
{
    if (v < 0)
    {
        uart_putc('-');
        print_u32((uint32_t)(-(v + 1)) + 1UL);
    }
    else
    {
        print_u32((uint32_t)v);
    }
}

/* Float with `dec` decimals (0..4). */
static void print_f(float v, uint8_t dec)
{
    uint32_t scale = 1;
    uint32_t scaled;
    uint8_t i;

    for (i = 0; i < dec; i++)
    {
        scale *= 10;
    }

    if (v < 0.0f)
    {
        uart_putc('-');
        v = -v;
    }

    if (v > 4.0e9f / (float)scale)
    {
        v = 4.0e9f / (float)scale;   /* keep v * scale in uint32_t */
    }

    scaled = (uint32_t)(v * (float)scale + 0.5f);

    print_u32(scaled / scale);

    if (dec)
    {
        uint32_t frac = scaled % scale;

        uart_putc('.');

        /* leading zeros of the fraction */
        for (scale /= 10; scale > 1 && frac < scale; scale /= 10)
        {
            uart_putc('0');
        }

        print_u32(frac);
    }
}

/* Duty in 0.1% steps -> "12.5%" */
static void print_duty(uint16_t d)
{
    print_u32(d / 10);
    uart_putc('.');
    uart_putc((char)('0' + d % 10));
    uart_putc('%');
}

static void nl(void)
{
    print_P(PSTR("\r\n"));
=======
static void motor_set(uint8_t duty)
{
    OCR1A = duty;
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827
}


/* ---------- encoder (C1 on INT0 / D2, C2 on INT1 / D3) ---------- */

typedef struct
{
    uint32_t a;         /* C1 pulses */
    uint32_t b;         /* C2 pulses */
    uint32_t b_high;    /* C1 pulses that came while C2 was high */
} counts_t;

static void encoder_init(void)
{
<<<<<<< HEAD
    print_P(pass ? PSTR("[PASS] ") : PSTR("[FAIL] "));
    print_P(name);
    nl();
=======
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD |= (1 << PD2) | (1 << PD3);       /* pull-ups */
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827

    /* Both on the rising edge */
    EICRA = (1 << ISC01) | (1 << ISC00) | (1 << ISC11) | (1 << ISC10);
    EIMSK = (1 << INT0) | (1 << INT1);
}

static void snapshot(counts_t *c)
{
    cli();
    c->a = pulses_a;
    c->b = pulses_b;
    c->b_high = b_high_at_a;
    sei();
}

/* Encoder pulses counted over one second. */
static void count_one_second(counts_t *c)
{
    counts_t s, e;

    snapshot(&s);
    _delay_ms(1000);
    snapshot(&e);

    c->a = e.a - s.a;
    c->b = e.b - s.b;
    c->b_high = e.b_high - s.b_high;
}

/* "M1" / "M2" */
static void print_m(uint8_t m)
{
    print_P(m == M1 ? PSTR("M1") : PSTR("M2"));
}


/* ---------- start button (D4 to GND) ---------- */

static void button_init(void)
{
    DDRD &= ~(1 << PD4);
    PORTD |= (1 << PD4);    /* pull-up: reads LOW when pressed */
}

<<<<<<< HEAD
static uint8_t button_down(void)
{
    return !(PIND & (1 << PD4));
}


/* ============================================================
 * MOTORS (Timer1, phase-correct PWM, TOP = ICR1)
 *
 * Duty is in 0.1% steps: 0 = off (EN LOW, coast), 1000 = 100%.
 * At duty 0 OCR = 0 holds RPWM LOW and EN is LOW: bridge fully
 * off, no stray pulses.
 * ============================================================ */

typedef struct
{
    uint16_t hz;
    uint8_t  cs;     /* Timer1 clock select bits */
    uint16_t top;    /* f = 16 MHz / (2 * N * TOP) */
} pwmf_t;

/* BTS7960 datasheet limit is 25 kHz. */
static const pwmf_t pwmf[] =
{
    {   500, (1 << CS11), 2000 },    /* N = 8 */
    {  1000, (1 << CS11), 1000 },
    {  4000, (1 << CS10), 2000 },    /* N = 1 */
    { 10000, (1 << CS10),  800 },
    { 20000, (1 << CS10),  400 },
};

#define PWMF_N          (sizeof(pwmf) / sizeof(pwmf[0]))
#define PWMF_DEFAULT    2            /* 4 kHz until step 5 picks */

static uint8_t pwm_idx = PWMF_DEFAULT;
static uint16_t duty[2];
static uint32_t run_since[2];   /* millis() when duty reached STALL_DUTY */
static uint8_t motor_ok[2];     /* passed the spin check */

static void en_on(uint8_t m)
{
    if (m == M1) PORTD |= (1 << PD5); else PORTD |= (1 << PD6);
}

static void en_off(uint8_t m)
{
    if (m == M1) PORTD &= ~(1 << PD5); else PORTD &= ~(1 << PD6);
}

/* Only call with both motors at duty 0. */
static void pwm_set_freq(uint8_t i)
{
    TCCR1B = 0;                      /* timer stopped */
    /* Mode 10. OC1A/B stay connected all the time: with OCR = 0
     * phase-correct PWM holds the pin steadily LOW. (Disconnecting
     * would freeze the internal OC1x latch, possibly HIGH, and the
     * next connect would give a full-on pulse.) */
    TCCR1A = (1 << WGM11) | (1 << COM1A1) | (1 << COM1B1);
    ICR1 = pwmf[i].top;
    OCR1A = 0;
    OCR1B = 0;
    TCNT1 = 0;
    TCCR1B = (1 << WGM13) | pwmf[i].cs;
    pwm_idx = i;
}

static void motors_init(void)
{
    /* EN LOW and every PWM pin LOW before they become outputs */
    PORTD &= ~((1 << PD5) | (1 << PD6));
    DDRD |= (1 << PD5) | (1 << PD6);

    PORTB &= ~((1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4));
    DDRB |= (1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4);

    pwm_set_freq(PWMF_DEFAULT);
}

static void motor_set(uint8_t m, uint16_t d)
{
    uint16_t ocr;

    if (d > 1000)
    {
        d = 1000;
    }

    ocr = (uint16_t)(((uint32_t)d * pwmf[pwm_idx].top + 500UL) / 1000UL);

    if (d == 0)
    {
        en_off(m);       /* first: bridge off */

        if (m == M1) OCR1A = 0; else OCR1B = 0;
    }
    else
    {
        if (m == M1) OCR1A = ocr; else OCR1B = ocr;

        en_on(m);
    }

    /* Stall guard timer starts when the drive reaches STALL_DUTY */
    if (d >= STALL_DUTY && duty[m] < STALL_DUTY)
    {
        run_since[m] = millis();
    }

    duty[m] = d;
}

static void motors_off(void)
{
    motor_set(M1, 0);
    motor_set(M2, 0);
}

/* Bit mask of the motors that passed the spin check. */
static uint8_t ok_mask(void)
{
    return (uint8_t)((motor_ok[M1] ? 1 : 0) | (motor_ok[M2] ? 2 : 0));
}


/* ============================================================
 * ENCODERS (quadrature x2: both edges of A, B read for direction)
 * ============================================================ */

typedef struct
{
    int32_t  pos;        /* raw: + one way, - the other */
    uint32_t edges;      /* every A edge, either direction */
    uint32_t glitches;
    uint32_t last_us;
    uint32_t last_ms;
} enc_t;

static volatile enc_t enc[2];
static int8_t enc_sign[2] = { ENC_SIGN_M1, ENC_SIGN_M2 };
static uint8_t enc_b_ok[2] = { 1, 1 };
static float cpr[2] =               /* counts per WHEEL turn */
{
    2.0f * ENC_PPR * GEAR_RATIO,
    2.0f * ENC_PPR * GEAR_RATIO
};

/* A and B equal -> one direction, different -> the other. This
 * holds for rising and falling edges of A alike. */
static inline void enc_edge(volatile enc_t *e, uint8_t same)
{
    uint32_t now = micros_noint();

    if (now - e->last_us < ENC_GLITCH_US)
    {
        e->glitches++;
    }

    e->last_us = now;
    e->last_ms = ms_ticks;
    e->edges++;

    if (same)
    {
        e->pos++;
    }
    else
    {
        e->pos--;
    }
}

ISR(INT0_vect)
{
    uint8_t a = (PIND >> PD2) & 1;
    uint8_t b = (PINB >> PB0) & 1;

    enc_edge(&enc[M1], a == b);
}

ISR(INT1_vect)
{
    uint8_t a = (PIND >> PD3) & 1;
    uint8_t b = (PINB >> PB5) & 1;

    enc_edge(&enc[M2], a == b);
}

static void encoders_init(void)
{
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD |= (1 << PD2) | (1 << PD3);

    DDRB &= ~((1 << PB0) | (1 << PB5));
    PORTB |= (1 << PB0) | (1 << PB5);

    /* Any logical change on INT0 and INT1 */
    EICRA = (1 << ISC00) | (1 << ISC10);

    EIFR = (1 << INTF0) | (1 << INTF1);
    EIMSK = (1 << INT0) | (1 << INT1);
}

/* Atomic copy of one encoder's counters. */
static void enc_snap(uint8_t m, enc_t *out)
{
    uint8_t sreg = SREG;

    cli();
    out->pos      = enc[m].pos;
    out->edges    = enc[m].edges;
    out->glitches = enc[m].glitches;
    out->last_us  = enc[m].last_us;
    out->last_ms  = enc[m].last_ms;
    SREG = sreg;
}

static uint32_t enc_edges(uint8_t m)
{
    enc_t s;

    enc_snap(m, &s);

    return s.edges;
}

static uint32_t enc_glitches(uint8_t m)
{
    enc_t s;

    enc_snap(m, &s);

    return s.glitches;
}

/* Edges/second -> wheel rpm, and wheel rpm -> m/s */
static float to_rpm(uint8_t m, float edges_per_s)
{
    return edges_per_s * 60.0f / cpr[m];
}

static float rpm_to_ms(float rpm)
{
    return rpm / 60.0f * WHEEL_C_M;
}


/* ============================================================
 * CURRENT SENSE (R_IS on A4 / A5, ADC interrupt, both channels
 * alternately, ~4.8 kHz each - not locked to the PWM, so the
 * average over many samples is the average battery current)
 * ============================================================ */

static volatile uint8_t  adc_m = 0;
static volatile uint32_t is_sum[2];
static volatile uint32_t is_n[2];
static volatile uint16_t is_peak[2];
static volatile uint32_t is_filt[2];    /* raw x 256, ~50 ms */
static volatile uint16_t is_fault[2];   /* hits since the last gap */
static volatile uint32_t is_fault_ms[2];

static uint8_t cs_ok = 0;               /* set by step 3 */
static float is_offset[2];              /* raw counts at 0 A */

ISR(ADC_vect)
{
    uint16_t v = ADC;
    uint8_t m = adc_m;

    /* Next conversion on the other channel */
    adc_m = m ^ 1;
    ADMUX = (uint8_t)((1 << REFS0) | (4 + (m ^ 1)));
    ADCSRA |= (1 << ADSC);

    is_sum[m] += v;
    is_n[m]++;

    if (v > is_peak[m])
    {
        is_peak[m] = v;
    }

    is_filt[m] = is_filt[m] - (is_filt[m] >> 8) + v;

    if (v >= IS_FAULT_ADC)
    {
        if (is_fault[m] < 60000)
        {
            is_fault[m]++;
        }

        is_fault_ms[m] = ms_ticks;
    }
}

static void adc_init(void)
{
    adc_m = 0;
    ADMUX = (1 << REFS0) | 4;                   /* AVcc, ADC4 */
    DIDR0 = (1 << ADC4D) | (1 << ADC5D);

    /* 16 MHz / 128 = 125 kHz, interrupt on every conversion */
    ADCSRA = (1 << ADEN) | (1 << ADIE) |
             (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    ADCSRA |= (1 << ADSC);
}

/* Starts a new averaging window for both channels. */
static void is_begin(void)
{
    uint8_t sreg = SREG;

    cli();
    is_sum[0] = 0;
    is_sum[1] = 0;
    is_n[0] = 0;
    is_n[1] = 0;
    is_peak[0] = 0;
    is_peak[1] = 0;
    SREG = sreg;
}

/* Average and peak raw counts since is_begin(). */
static void is_read(uint8_t m, float *avg, uint16_t *peak)
{
    uint32_t s, n;
    uint16_t p;
    uint8_t sreg = SREG;

    cli();
    s = is_sum[m];
    n = is_n[m];
    p = is_peak[m];
    SREG = sreg;

    *avg = n ? (float)s / (float)n : 0.0f;

    if (peak)
    {
        *peak = p;
    }
}

/* Raw counts -> battery current through that driver, mA. */
static float raw_to_ma(uint8_t m, float raw)
{
    float ma;

    if (!cs_ok)
    {
        return 0.0f;
    }

    ma = (raw - is_offset[m]) * MA_PER_COUNT;

    return ma > 0.0f ? ma : 0.0f;
}


/* ============================================================
 * SAFETY + WAITING
 * ============================================================ */

static void halt(PGM_P why)
{
    cli();                  /* nothing may turn a motor back on */
    motors_off();
    sei();                  /* keep the LED + UART timing alive */

    print_P(PSTR("\r\n!! STOPPED: "));
    print_P(why);
    print_P(PSTR("\r\n!! Reset the board to run again.\r\n"));

    while (1)
    {
        /* parked; the 1 Hz LED keeps blinking from the ISR */
    }
}

static uint8_t motor_stalled(uint8_t m)
{
    uint32_t last;
    uint8_t sreg;

    if (duty[m] < STALL_DUTY)
    {
        return 0;
    }

    sreg = SREG;
    cli();
    last = enc[m].last_ms;
    SREG = sreg;

    /* Count from the last edge or the start of the drive,
     * whichever is later */
    if ((int32_t)(run_since[m] - last) > 0)
    {
        last = run_since[m];
    }

    return (uint32_t)(millis() - last) > STALL_MS;
}

/* Called from every wait loop, once per ms: button = emergency
 * stop while a motor is driven, stall guard, current guard. */
static void service(void)
{
    static uint32_t last = 0;
    static uint8_t held = 0;
    uint32_t now = millis();
    uint8_t m;

    if (now == last)
    {
        return;
    }

    last = now;

    if (!button_down())
    {
        held = 0;
    }
    else if (held < 255)
    {
        held++;
    }

    if (held >= 10 && (duty[M1] || duty[M2]))
    {
        halt(PSTR("button pressed"));
    }

    if (motor_stalled(M1))
    {
        halt(PSTR("M1 stalled: driven but no encoder edges (jammed wheel,\r\n"
                  "   dead encoder, or the driver is not switching)"));
    }

    if (motor_stalled(M2))
    {
        halt(PSTR("M2 stalled: driven but no encoder edges (jammed wheel,\r\n"
                  "   dead encoder, or the driver is not switching)"));
    }

    if (!cs_ok)
    {
        return;
    }

    for (m = 0; m < 2; m++)
    {
        uint32_t f;
        uint16_t fault;
        uint8_t sreg = SREG;

        cli();
        f = is_filt[m];

        if ((uint32_t)(ms_ticks - is_fault_ms[m]) > IS_FAULT_GAP_MS)
        {
            is_fault[m] = 0;
        }

        fault = is_fault[m];
        SREG = sreg;

        if (fault > IS_FAULT_TRIP)
        {
            halt(m == M1
                 ? PSTR("M1 BTS7960 reports a FAULT on IS (over-temperature\r\n"
                        "   or short). Let it cool, check the motor wires.")
                 : PSTR("M2 BTS7960 reports a FAULT on IS (over-temperature\r\n"
                        "   or short). Let it cool, check the motor wires."));
        }

        if (raw_to_ma(m, (float)f / 256.0f) > I_TRIP_MA)
        {
            halt(m == M1
                 ? PSTR("M1 over-current (I_TRIP_MA). Shorted motor wires\r\n"
                        "   or a jammed gearbox.")
                 : PSTR("M2 over-current (I_TRIP_MA). Shorted motor wires\r\n"
                        "   or a jammed gearbox."));
        }
    }
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < ms)
    {
        service();
    }
}

/* Waits for a debounced press AND release. */
=======
/* Waits for a press, then for the release (20 ms debounce each). */
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827
static void button_wait(void)
{
    uint8_t stable = 0;

    while (stable < 20)
    {
        _delay_ms(1);
        stable = (PIND & (1 << PD4)) ? 0 : stable + 1;
    }

    stable = 0;

    while (stable < 20)
    {
        _delay_ms(1);
        stable = (PIND & (1 << PD4)) ? stable + 1 : 0;
    }
}

<<<<<<< HEAD
/* Ramps every motor in `mask` to `to`, RAMP_STEP per RAMP_MS. */
static void ramp(uint8_t mask, uint16_t to)
{
    uint8_t busy = 1;
    uint8_t m;

    while (busy)
    {
        busy = 0;

        for (m = 0; m < 2; m++)
        {
            uint16_t d = duty[m];

            if (!(mask & (1 << m)) || d == to)
            {
                continue;
            }

            if (d < to)
            {
                d = (uint16_t)((to - d > RAMP_STEP) ? d + RAMP_STEP : to);
            }
            else
            {
                d = (uint16_t)((d - to > RAMP_STEP) ? d - RAMP_STEP : to);
            }

            motor_set(m, d);
            busy = 1;
        }

        if (busy)
        {
            delay_ms(RAMP_MS);
        }
    }
}

/* Waits until every wheel in `mask` has stopped.
 * 1 = all stopped within STOP_WAIT_MS. */
static uint8_t wait_stopped(uint8_t mask)
{
    uint32_t start = millis();
    uint8_t m, moving;
    enc_t s;

    do
    {
        service();
        moving = 0;

        for (m = 0; m < 2; m++)
        {
            if (mask & (1 << m))
            {
                enc_snap(m, &s);

                if ((uint32_t)(millis() - s.last_ms) < STOP_GAP_MS)
                {
                    moving = 1;
                }
            }
        }

        if (!moving)
        {
            return 1;
        }
    } while ((uint32_t)(millis() - start) < STOP_WAIT_MS);

    return 0;
}


/* ============================================================
 * MEASURING
 * ============================================================ */

typedef struct
{
    uint32_t edges;
    int32_t  fwd;        /* signed counts, + = forward */
    float    rpm;        /* wheel */
    float    ma;         /* battery current, average */
    float    peak_ma;
} meas_t;

/* Both wheels and currents over `ms` (motors already running). */
static void measure(uint32_t ms, meas_t out[2])
{
    enc_t a[2], b[2];
    float avg;
    uint16_t peak;
    uint8_t m;

    enc_snap(M1, &a[M1]);
    enc_snap(M2, &a[M2]);
    is_begin();

    delay_ms(ms);

    enc_snap(M1, &b[M1]);
    enc_snap(M2, &b[M2]);

    for (m = 0; m < 2; m++)
    {
        out[m].edges = b[m].edges - a[m].edges;
        out[m].fwd   = (b[m].pos - a[m].pos) * enc_sign[m];
        out[m].rpm   = to_rpm(m, (float)out[m].edges * 1000.0f / (float)ms);

        is_read(m, &avg, &peak);
        out[m].ma      = raw_to_ma(m, avg);
        out[m].peak_ma = raw_to_ma(m, (float)peak);
    }
}

/* Motor current while the switch is on = battery current / duty.
 * Meaningless at very low duty, so 0 there. */
static float motor_ma(float batt_ma, uint16_t d)
{
    return d >= 100 ? batt_ma * 1000.0f / (float)d : 0.0f;
}


/* ============================================================
 * LAUNCH LOG
 * ============================================================ */

static uint8_t log_e[2][LOG_N];     /* encoder edges per sample */
static uint8_t log_i[2][LOG_N];     /* IS raw average / 4 */

typedef struct
{
    float    top_rpm;    /* average of the last 100 ms */
    uint16_t t63;        /* ms to 63% of top (mechanical time const.) */
    uint16_t t90;        /* ms to 90% of top */
    float    peak_ma;    /* highest 5 ms average battery current */
    float    acc;        /* highest acceleration, m/s^2 (no load) */
    float    dist_m;     /* wheel travel in the logged second */
} launch_t;

/* 0 -> 100% instantly on every motor in `mask`, logs LOG_N
 * samples. The motors are left running at 100%. */
static void launch(uint8_t mask)
{
    uint32_t prev[2], now_e, t0, next;
    float avg;
    uint16_t k;
    uint8_t m;

    prev[M1] = enc_edges(M1);
    prev[M2] = enc_edges(M2);
    is_begin();

    t0 = millis();

    for (m = 0; m < 2; m++)
    {
        if (mask & (1 << m))
        {
            motor_set(m, 1000);     /* no soft start: race start */
        }
    }

    for (k = 0; k < LOG_N; k++)
    {
        next = t0 + (uint32_t)(k + 1) * LOG_MS;

        while ((int32_t)(millis() - next) < 0)
        {
            service();
        }

        for (m = 0; m < 2; m++)
        {
            uint32_t d;

            now_e = enc_edges(m);
            d = now_e - prev[m];
            prev[m] = now_e;

            log_e[m][k] = (uint8_t)(d > 255 ? 255 : d);

            is_read(m, &avg, 0);
            log_i[m][k] = (uint8_t)(avg / 4.0f + 0.5f > 255.0f
                                    ? 255 : (uint8_t)(avg / 4.0f + 0.5f));
        }

        is_begin();
    }
}

/* Smoothed edges per sample around sample k (k-LOG_SMOOTH+1..k) */
static float log_speed(uint8_t m, uint16_t k)
{
    uint16_t i, n = 0;
    uint16_t sum = 0;

    for (i = (k + 1 >= LOG_SMOOTH) ? k + 1 - LOG_SMOOTH : 0; i <= k; i++)
    {
        sum += log_e[m][i];
        n++;
    }

    return (float)sum / (float)n;
}

/* Edges per sample -> wheel rpm */
static float sample_rpm(uint8_t m, float e)
{
    return to_rpm(m, e * 1000.0f / (float)LOG_MS);
}

/* Time at the end of sample k, minus half a smoothing window of
 * lag. Never 0, so 0 can mean "not reached". */
static uint16_t log_time(uint16_t k)
{
    uint16_t t = (uint16_t)((k + 1) * LOG_MS);
    uint16_t lag = (LOG_SMOOTH * LOG_MS) / 2;

    return (t > lag + LOG_MS) ? (uint16_t)(t - lag) : LOG_MS;
}

static void launch_analyse(uint8_t m, launch_t *L)
{
    uint16_t k, top_n = 100 / LOG_MS;
    uint32_t sum = 0, total = 0;
    float top, s, prev_s = 0.0f, dv;
    uint8_t got63 = 0, got90 = 0;
    uint8_t peak_i = 0;

    for (k = LOG_N - top_n; k < LOG_N; k++)
    {
        sum += log_e[m][k];
    }

    top = (float)sum / (float)top_n;    /* edges per sample */

    L->top_rpm = sample_rpm(m, top);
    L->t63 = 0;
    L->t90 = 0;
    L->acc = 0.0f;

    /* Wheel barely moving: no meaningful rise times (0 = not
     * reached, so the checks fail) */
    if (top < 2.0f)
    {
        got63 = 1;
        got90 = 1;
    }

    for (k = 0; k < LOG_N; k++)
    {
        total += log_e[m][k];

        if (log_i[m][k] > peak_i)
        {
            peak_i = log_i[m][k];
        }

        s = log_speed(m, k);

        if (!got63 && s >= top * 0.63f)
        {
            got63 = 1;
            L->t63 = log_time(k);
        }

        if (!got90 && s >= top * 0.90f)
        {
            got90 = 1;
            L->t90 = log_time(k);
        }

        /* Acceleration over one smoothing window */
        if (k >= LOG_SMOOTH)
        {
            prev_s = log_speed(m, k - LOG_SMOOTH);
            dv = rpm_to_ms(sample_rpm(m, s)) - rpm_to_ms(sample_rpm(m, prev_s));

            if (dv / (LOG_SMOOTH * LOG_MS / 1000.0f) > L->acc)
            {
                L->acc = dv / (LOG_SMOOTH * LOG_MS / 1000.0f);
            }
        }
    }

    L->peak_ma = raw_to_ma(m, (float)peak_i * 4.0f);
    L->dist_m = (float)total / cpr[m] * WHEEL_C_M;
}

static void launch_print(uint8_t m, const launch_t *L)
{
    print_P(PSTR("  "));
    print_m(m);
    print_P(PSTR(": top "));
    print_f(L->top_rpm, 0);
    print_P(PSTR(" rpm ("));
    print_f(rpm_to_ms(L->top_rpm), 2);
    print_P(PSTR(" m/s)  t63 "));
    print_u32(L->t63);
    print_P(PSTR(" ms  t90 "));
    print_u32(L->t90);
    print_P(PSTR(" ms\r\n      max accel "));
    print_f(L->acc, 1);
    print_P(PSTR(" m/s^2  peak "));
    print_f(L->peak_ma, 0);
    print_P(PSTR(" mA  wheel travel in 1 s "));
    print_f(L->dist_m, 2);
    print_P(PSTR(" m\r\n"));
}

/* CSV of the log for the motors in `mask`. */
static void launch_csv(uint8_t mask)
{
    uint16_t k;
    uint8_t m;

    print_P(PSTR("  CSV (paste into a spreadsheet):\r\nt_ms"));

    for (m = 0; m < 2; m++)
    {
        if (mask & (1 << m))
        {
            print_P(PSTR(","));
            print_m(m);
            print_P(PSTR("_edges,"));
            print_m(m);
            print_P(PSTR("_rpm,"));
            print_m(m);
            print_P(PSTR("_mA"));
        }
    }

    nl();

    for (k = 0; k < LOG_N; k++)
    {
        print_u32((uint32_t)(k + 1) * LOG_MS);

        for (m = 0; m < 2; m++)
        {
            if (mask & (1 << m))
            {
                uart_putc(',');
                print_u32(log_e[m][k]);
                uart_putc(',');
                print_f(sample_rpm(m, log_speed(m, k)), 0);
                uart_putc(',');
                print_f(raw_to_ma(m, (float)log_i[m][k] * 4.0f), 0);
            }
        }

        nl();
    }

    print_P(PSTR("  END CSV\r\n"));
}


/* ============================================================
 * RESULTS (filled in by the tests, printed in the summary)
 * ============================================================ */

typedef struct
{
    uint16_t duty_start;     /* breaks away from standstill */
    uint16_t duty_stop;      /* lowest duty that keeps it turning */
    float    slope;          /* rpm per 0.1% duty */
    float    icpt;           /* rpm at duty 0 (line fit) */
    float    top_rpm;        /* solo, 100%, steady */
    float    noload_ma;      /* battery current at 100%, no load */
    launch_t launch;
    uint16_t coast_ms;
    float    coast_m;
    float    dual_rpm;       /* both at 100% together */
} res_t;

static res_t res[2];
static float trim[2] = { 1.0f, 1.0f };


/* ============================================================
 * TESTS
 * ============================================================ */

/* Edges on both encoders over `ms`. */
static uint32_t movement(uint32_t ms)
{
    uint32_t a = enc_edges(M1) + enc_edges(M2);

    delay_ms(ms);

    return enc_edges(M1) + enc_edges(M2) - a;
}

/* Boot: drivers are off, so nothing may turn. */
static void boot_check(void)
{
    if (movement(500) >= 5)
    {
        print_P(PSTR("!! Encoders count with the drivers OFF. Either a wheel\r\n"
                  "!! is moving (unplug the battery!) or an encoder line\r\n"
                  "!! is noisy. Step 1 will tell which.\r\n"));
    }
}

/* 1. Nothing should count while the drivers are off. */
static void test_idle_noise(void)
{
    uint32_t g0 = enc_glitches(M1) + enc_glitches(M2);
    uint32_t n;

    print_header(PSTR("1. ENCODER NOISE, DRIVERS OFF"));
    print_P(PSTR("Do not touch the wheels for 2 s.\r\n"));

    n = movement(2000);

    print_P(PSTR("  edges: "));
    print_u32(n);
    print_P(PSTR("  glitches: "));
    print_u32(enc_glitches(M1) + enc_glitches(M2) - g0);
    nl();

    check(PSTR("1. wheels still and encoders silent with drivers off"), n == 0);
}

/* 2. You turn the wheel; the encoder is calibrated from it. */
static void test_hand_turn(uint8_t m)
{
    uint8_t other = (m == M1) ? M2 : M1;
    enc_t a, b, oa, ob;
    uint32_t edges, oedges, apos;
    int32_t pos;
    float meas_cpr, gear;

    print_header(m == M1 ? PSTR("2. HAND TURN - M1 WHEEL")
                         : PSTR("2. HAND TURN - M2 WHEEL"));
    print_P(PSTR("Put a mark on the "));
    print_m(m);
    print_P(PSTR(" tyre. Turn that wheel FORWARD (the way it\r\n"
              "turns when the car drives forward) exactly "));
    print_u32(HAND_TURNS);
    print_P(PSTR(" full turns,\r\n"
              "slowly, then press the button. Don't touch the other wheel.\r\n"));

    enc_snap(m, &a);
    enc_snap(other, &oa);

    button_wait();

    enc_snap(m, &b);
    enc_snap(other, &ob);

    edges  = b.edges - a.edges;
    pos    = b.pos - a.pos;
    oedges = ob.edges - oa.edges;
    apos   = (uint32_t)(pos < 0 ? -pos : pos);

    print_P(PSTR("  edges "));
    print_u32(edges);
    print_P(PSTR("  signed count "));
    print_i32(pos);
    print_P(PSTR("  other encoder "));
    print_u32(oedges);
    nl();

    if (!check(PSTR("2. encoder channel A counts when the wheel turns"),
               edges >= (uint32_t)HAND_TURNS * ENC_PPR))
    {
        if (oedges >= (uint32_t)HAND_TURNS * ENC_PPR)
        {
            print_P(PSTR("  -> the OTHER encoder counted: M1 and M2 encoder\r\n"
                      "     wires are swapped.\r\n"));
        }
        else
        {
            print_P(PSTR("  -> no pulses: check encoder VCC (5 V), GND and C1.\r\n"));
        }

        print_P(PSTR("  Keeping the nominal counts per turn.\r\n"));
        enc_b_ok[m] = 0;
        return;
    }

    check(PSTR("2. other encoder stayed still (encoders not swapped)"),
          oedges < edges / 10);

    /* With B dead, rising and falling edges of A count opposite
     * ways and the signed count stays near zero. */
    if (!check(PSTR("2. channel B gives the direction (counts add up)"),
               apos * 10UL >= edges * 8UL))
    {
        print_P(PSTR("  -> check encoder C2 wire (M1: D8, M2: D13 via 1 k).\r\n"
                  "     Speeds still work; direction checks are skipped.\r\n"));
        enc_b_ok[m] = 0;
    }
    else if (pos * enc_sign[m] < 0)
    {
        enc_sign[m] = (int8_t)-enc_sign[m];

        print_P(PSTR("[INFO] forward counted down: set ENC_SIGN_"));
        print_m(m);
        print_P(enc_sign[m] > 0 ? PSTR(" 1") : PSTR(" -1"));
        print_P(PSTR(" (in use for this run)\r\n"));
    }

    meas_cpr = (float)edges / (float)HAND_TURNS;
    gear = meas_cpr / (2.0f * ENC_PPR);

    print_P(PSTR("  counts per wheel turn: "));
    print_f(meas_cpr, 1);
    print_P(PSTR("  -> gear ratio 1:"));
    print_f(gear, 2);
    print_P(PSTR(" (setting 1:"));
    print_f(GEAR_RATIO, 2);
    print_P(PSTR(")\r\n"));

    if (!check(PSTR("2. gear ratio within 15% of GEAR_RATIO"),
               gear > GEAR_RATIO * 0.85f && gear < GEAR_RATIO * 1.15f))
    {
        print_P(PSTR("  -> either the turns were not exactly "));
        print_u32(HAND_TURNS);
        print_P(PSTR(", or the gearbox\r\n"
                  "     is another ratio. Repeat to be sure, then set\r\n"
                  "     GEAR_RATIO to the measured value.\r\n"));
    }

    /* The measured value is used from here on */
    cpr[m] = meas_cpr;
}

/* 3. IS offset with the bridge on and the motor still. */
static void test_current_zero(void)
{
    float off_en[2], on_en[2];
    uint8_t m;

    print_header(PSTR("3. CURRENT SENSE ZERO"));

    is_begin();
    delay_ms(200);
    is_read(M1, &off_en[M1], 0);
    is_read(M2, &off_en[M2], 0);

    /* EN HIGH, both inputs LOW: low sides on, motor still */
    en_on(M1);
    en_on(M2);
    delay_ms(50);
    is_begin();
    delay_ms(200);
    is_read(M1, &on_en[M1], 0);
    is_read(M2, &on_en[M2], 0);
    en_off(M1);
    en_off(M2);

    cs_ok = 1;

    for (m = 0; m < 2; m++)
    {
        print_P(PSTR("  "));
        print_m(m);
        print_P(PSTR(" IS raw: driver off "));
        print_f(off_en[m], 1);
        print_P(PSTR(", driver on "));
        print_f(on_en[m], 1);
        print_P(PSTR(" (0-1023)\r\n"));

        is_offset[m] = on_en[m];

        if (off_en[m] > 100.0f || on_en[m] > 100.0f)
        {
            cs_ok = 0;
        }
    }

    if (!check(PSTR("3. IS reads near 0 V with no current (1 k fitted)"), cs_ok))
    {
        print_P(PSTR("  -> IS floats high: no resistor from R_IS to GND, or\r\n"
                  "     A4/A5 not wired. Current readings and the current\r\n"
                  "     guard are OFF for this run (stall guard still on).\r\n"));
    }
}

/* 4. Short spin at 30%. A motor that fails is skipped later. */
static void test_spin(uint8_t m)
{
    uint8_t other = (m == M1) ? M2 : M1;
    meas_t r[2];

    print_header(m == M1 ? PSTR("4. SPIN CHECK - M1 (D9)")
                         : PSTR("4. SPIN CHECK - M2 (D10)"));

    ramp((uint8_t)(1 << m), 300);
    delay_ms(300);
    measure(500, r);
    motor_set(m, 0);

    print_P(PSTR("  30%: "));
    print_f(r[m].rpm, 0);
    print_P(PSTR(" rpm, battery "));
    print_f(r[m].ma, 0);
    print_P(PSTR(" mA, other wheel "));
    print_u32(r[other].edges);
    print_P(PSTR(" edges\r\n"));

    if (!check(PSTR("4. wheel turns at 30%"), r[m].edges >= 20))
    {
        if (r[other].edges >= 20)
        {
            print_P(PSTR("  -> the OTHER wheel turned: driver boards or encoder\r\n"
                      "     wires are swapped between M1 and M2.\r\n"));
        }
        else
        {
            print_P(PSTR("  -> check B+/B- (battery, fuse), M+/M-, VCC 5 V on the\r\n"
                      "     IBT-2, EN (D5/D6) and RPWM (D9/D10) wires, GND.\r\n"));
        }

        print_P(PSTR("  This motor is skipped from here on.\r\n"));
        motor_ok[m] = 0;
        wait_stopped(3);
        return;
    }

    motor_ok[m] = 1;

    if (enc_b_ok[m])
    {
        if (!check(PSTR("4. wheel turns FORWARD"), r[m].fwd > 0))
        {
            print_P(PSTR("  -> swap M+ and M- on this IBT-2 board.\r\n"));
        }
    }

    check(PSTR("4. other wheel stays still (boards not crossed)"),
          r[other].edges < 10);

    wait_stopped(3);
}

/* 5. Same duty at each PWM frequency: the one that gives the most
 * speed loses the least in the driver. */
static void test_pwm_freq(void)
{
    static const uint16_t duties[2] = { 300, 600 };
    uint8_t mask = ok_mask();
    float score[PWMF_N];
    float best = 0.0f;
    uint8_t i, j, m, pick = 0;
    meas_t r[2];

    print_header(PSTR("5. PWM FREQUENCY"));

    if (!mask)
    {
        print_P(PSTR("  Skipped: no motor passed the spin check.\r\n"));
        return;
    }

    print_P(PSTR("  freq_Hz,duty,M1_rpm,M1_mA,M2_rpm,M2_mA\r\n"));

    for (i = 0; i < PWMF_N; i++)
    {
        motors_off();
        pwm_set_freq(i);
        score[i] = 0.0f;

        for (j = 0; j < 2; j++)
        {
            ramp(mask, duties[j]);
            delay_ms(500);
            measure(1000, r);

            print_P(PSTR("  "));
            print_u32(pwmf[i].hz);
            uart_putc(',');
            print_duty(duties[j]);

            for (m = 0; m < 2; m++)
            {
                uart_putc(',');
                print_f(r[m].rpm, 0);
                uart_putc(',');
                print_f(r[m].ma, 0);

                if (j == 0 && (mask & (1 << m)))
                {
                    score[i] += r[m].rpm;
                }
            }

            nl();
        }
    }

    motors_off();
    wait_stopped(mask);

    for (i = 0; i < PWMF_N; i++)
    {
        if (score[i] > best)
        {
            best = score[i];
        }
    }

    /* Within 3% of the best, the higher frequency wins: silent,
     * smoother motor current. */
    for (i = 0; i < PWMF_N; i++)
    {
        if (score[i] >= best * 0.97f)
        {
            pick = i;
        }
    }

    pwm_set_freq(pick);

    print_P(PSTR("  Best: "));
    print_u32(pwmf[pick].hz);
    print_P(PSTR(" Hz (most speed at 30%; within 3% the higher\r\n"
              "  frequency is taken). The rest of the test uses it.\r\n"));

    check(PSTR("5. speed at 30% similar at every frequency (within 40%)"),
          score[0] > best * 0.6f && score[PWMF_N - 1] > best * 0.6f);
}

/* 6. Lowest duty that starts the wheel, and lowest that keeps it
 * turning once it moves. 0 = never started (motor too stiff). */
static uint8_t test_deadband(uint8_t m)
{
    uint16_t d, start = 0, stop = 0;
    uint32_t e0;

    print_P(PSTR("\r\n  6. Deadband\r\n"));

    wait_stopped((uint8_t)(1 << m));

    /* Up in 0.5% steps until the wheel breaks away */
    for (d = 10; d <= DEADBAND_MAX; d += 5)
    {
        motor_set(m, d);
        e0 = enc_edges(m);
        delay_ms(120);

        if (enc_edges(m) - e0 >= 3)
        {
            start = d;
            break;
        }
    }

    if (!check(PSTR("6. wheel starts below 40% duty"), start != 0))
    {
        motor_set(m, 0);
        print_P(PSTR("  -> very stiff gearbox or a weak supply. Sweep and\r\n"
                  "     launch skipped for this motor.\r\n"));
        motor_ok[m] = 0;
        wait_stopped((uint8_t)(1 << m));
        return 0;
    }

    /* Spin up, then come down in 0.5% steps until it stops */
    ramp((uint8_t)(1 << m), 500);
    delay_ms(300);
    ramp((uint8_t)(1 << m), start + 100 > 1000 ? 1000 : start + 100);
    delay_ms(300);

    d = duty[m];
    stop = d;

    while (d > 5)
    {
        d -= 5;
        motor_set(m, d);
        delay_ms(60);
        e0 = enc_edges(m);
        delay_ms(90);

        if (enc_edges(m) - e0 < 2)
        {
            break;          /* stopped at d: last good was stop */
        }

        stop = d;
    }

    motor_set(m, 0);
    wait_stopped((uint8_t)(1 << m));

    res[m].duty_start = start;
    res[m].duty_stop = stop;

    print_P(PSTR("  starts at "));
    print_duty(start);
    print_P(PSTR(", keeps turning down to "));
    print_duty(stop);
    nl();

    return 1;
}

/* 7. Steady speed at 10..100% and a straight-line fit. */
static void test_sweep(uint8_t m)
{
    float rpm[10], x, sx = 0, sy = 0, sxx = 0, sxy = 0, n = 0;
    float worst = 0.0f, lo, hi;
    uint32_t g0 = enc_glitches(m);
    uint8_t i, mono = 1;
    meas_t r[2];

    print_P(PSTR("\r\n  7. Speed sweep\r\n"
              "  duty,wheel_rpm,m_s,battery_mA,motor_mA\r\n"));

    for (i = 0; i < 10; i++)
    {
        uint16_t d = (uint16_t)(i + 1) * 100;

        ramp((uint8_t)(1 << m), d);
        delay_ms(400);
        measure(800, r);

        rpm[i] = r[m].rpm;

        print_P(PSTR("  "));
        print_duty(d);
        uart_putc(',');
        print_f(rpm[i], 1);
        uart_putc(',');
        print_f(rpm_to_ms(rpm[i]), 3);
        uart_putc(',');
        print_f(r[m].ma, 0);
        uart_putc(',');
        print_f(motor_ma(r[m].ma, d), 0);
        nl();

        /* Below the deadband several steps read 0: not a failure */
        if (i && rpm[i - 1] > 0.0f && rpm[i] <= rpm[i - 1])
        {
            mono = 0;
        }

        if (i == 9)
        {
            res[m].top_rpm = rpm[i];
            res[m].noload_ma = r[m].ma;
        }

        /* Fit only where the wheel turns freely */
        if (d >= res[m].duty_stop + 50 && rpm[i] > 0.0f)
        {
            x = (float)d;
            sx += x;
            sy += rpm[i];
            sxx += x * x;
            sxy += x * rpm[i];
            n += 1.0f;
        }
    }

    motor_set(m, 0);

    check(PSTR("7. speed rises with every duty step"), mono);

    if (n >= 3.0f && (n * sxx - sx * sx) > 0.0f)
    {
        res[m].slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        res[m].icpt = (sy - res[m].slope * sx) / n;

        for (i = 0; i < 10; i++)
        {
            x = (float)((i + 1) * 100);

            if (x >= (float)(res[m].duty_stop + 50) && rpm[i] > 0.0f)
            {
                float e = rpm[i] - (res[m].slope * x + res[m].icpt);

                if (e < 0.0f) e = -e;
                if (e > worst) worst = e;
            }
        }

        print_P(PSTR("  fit: rpm = "));
        print_f(res[m].slope * 10.0f, 3);
        print_P(PSTR(" x duty% "));
        print_P(res[m].icpt < 0.0f ? PSTR("- ") : PSTR("+ "));
        print_f(res[m].icpt < 0.0f ? -res[m].icpt : res[m].icpt, 1);
        print_P(PSTR("   worst error "));
        print_f(worst, 1);
        print_P(PSTR(" rpm\r\n"));

        check(PSTR("7. speed is close to a straight line (within 8% of top)"),
              worst < res[m].top_rpm * 0.08f);
    }

    lo = RATED_RPM * 0.75f;
    hi = RATED_RPM * 1.25f;

    print_P(PSTR("  100%: "));
    print_f(res[m].top_rpm, 0);
    print_P(PSTR(" rpm = "));
    print_f(rpm_to_ms(res[m].top_rpm), 2);
    print_P(PSTR(" m/s no load (rated "));
    print_f(RATED_RPM, 0);
    print_P(PSTR(" rpm at 12 V; 3S LiPo is 11.1-12.6 V)\r\n"));

    if (!check(PSTR("7. top speed near the rating (75-125%)"),
               res[m].top_rpm > lo && res[m].top_rpm < hi))
    {
        print_P(PSTR("  -> low: flat battery or losses in the wires/driver.\r\n"
                  "     both wrong the same way: GEAR_RATIO or ENC_PPR.\r\n"));
    }

    print_P(PSTR("  glitches during the sweep: "));
    print_u32(enc_glitches(m) - g0);
    nl();

    if (!check(PSTR("7. encoder clean while the driver switches"),
               enc_glitches(m) == g0))
    {
        print_P(PSTR("  -> switching noise on the encoder: twist the motor\r\n"
                  "     wires, keep them away from the encoder cable, add\r\n"
                  "     100 nF across the motor terminals.\r\n"));
    }

    wait_stopped((uint8_t)(1 << m));
}

/* 8. Race start: 0 -> 100% with no ramp, then coast. */
static void test_launch(uint8_t m)
{
    uint32_t t_cut, e0;
    enc_t s;

    print_P(PSTR("\r\n  8. Launch: 0 -> 100% instantly, 1 s logged\r\n"));

    wait_stopped((uint8_t)(1 << m));
    delay_ms(300);

    launch((uint8_t)(1 << m));
    launch_analyse(m, &res[m].launch);

    /* Coast-down from full speed */
    e0 = enc_edges(m);
    t_cut = millis();
    motor_set(m, 0);
    wait_stopped((uint8_t)(1 << m));
    enc_snap(m, &s);

    res[m].coast_ms = (uint16_t)((int32_t)(s.last_ms - t_cut) > 0
                                 ? s.last_ms - t_cut : 0);
    res[m].coast_m = (float)(s.edges - e0) / cpr[m] * WHEEL_C_M;

    launch_print(m, &res[m].launch);

    print_P(PSTR("      coast to stop "));
    print_u32(res[m].coast_ms);
    print_P(PSTR(" ms, "));
    print_f(res[m].coast_m, 2);
    print_P(PSTR(" m of wheel travel\r\n"));

    check(PSTR("8. reaches 90% of top speed within the 1 s log"),
          res[m].launch.t90 > 0);

    launch_csv((uint8_t)(1 << m));
}

static void test_one_motor(uint8_t m)
{
    print_header(m == M1 ? PSTR("MOTOR 1 (D9)") : PSTR("MOTOR 2 (D10)"));

    if (!motor_ok[m])
    {
        print_P(PSTR("  Skipped: failed the spin check.\r\n"));
        return;
    }

    if (test_deadband(m))
    {
        test_sweep(m);
        test_launch(m);
    }
}

/* 9 + 10. Both motors together. */
static void test_both(void)
{
    static const uint16_t duties[2] = { 600, 1000 };
    meas_t r[2];
    float ratio[2];
    launch_t L[2];
    uint8_t j, m, ok;
    uint16_t skew;

    print_header(PSTR("9. BOTH MOTORS: MATCHING"));

    if (ok_mask() != 3)
    {
        print_P(PSTR("  Skipped: needs both motors working.\r\n"));
        return;
    }

    for (j = 0; j < 2; j++)
    {
        ramp(3, duties[j]);
        delay_ms(600);
        measure(1500, r);

        ratio[j] = (r[M2].rpm > 0.0f) ? r[M1].rpm / r[M2].rpm : 0.0f;

        print_P(PSTR("  "));
        print_duty(duties[j]);
        print_P(PSTR(": M1 "));
        print_f(r[M1].rpm, 1);
        print_P(PSTR(" rpm, M2 "));
        print_f(r[M2].rpm, 1);
        print_P(PSTR(" rpm, M1/M2 = "));
        print_f(ratio[j], 3);
        print_P(PSTR(", total "));
        print_f(r[M1].ma + r[M2].ma, 0);
        print_P(PSTR(" mA\r\n"));

        if (j == 1)
        {
            res[M1].dual_rpm = r[M1].rpm;
            res[M2].dual_rpm = r[M2].rpm;
        }
    }

    motors_off();

    /* Trim: the faster motor is scaled down to the slower one */
    if (ratio[1] > 1.0f)
    {
        trim[M1] = 1.0f / ratio[1];
    }
    else if (ratio[1] > 0.0f)
    {
        trim[M2] = ratio[1];
    }

    print_P(PSTR("  trim (multiply duty by): M1 "));
    print_f(trim[M1], 3);
    print_P(PSTR("  M2 "));
    print_f(trim[M2], 3);
    nl();

    check(PSTR("9. motors matched within 5% at 100%"),
          ratio[1] > 0.95f && ratio[1] < 1.05f);

    for (m = 0; m < 2; m++)
    {
        print_P(PSTR("  "));
        print_m(m);
        print_P(PSTR(" at 100% with both running: "));
        print_f(res[m].top_rpm > 0.0f ? res[m].dual_rpm * 100.0f / res[m].top_rpm : 0.0f, 0);
        print_P(PSTR("% of solo\r\n"));
    }

    check(PSTR("9. no supply sag with both on (> 95% of solo speed)"),
          res[M1].dual_rpm > res[M1].top_rpm * 0.95f &&
          res[M2].dual_rpm > res[M2].top_rpm * 0.95f);

    wait_stopped(3);
    delay_ms(300);

    print_header(PSTR("10. DUAL LAUNCH"));
    print_P(PSTR("  Both 0 -> 100% at once. If the board resets here, the\r\n"
              "  supply sags at launch (it will report a brown-out).\r\n"));

    launch(3);
    motors_off();

    launch_analyse(M1, &L[M1]);
    launch_analyse(M2, &L[M2]);
    launch_print(M1, &L[M1]);
    launch_print(M2, &L[M2]);

    ok = L[M1].t90 && L[M2].t90;
    skew = ok ? (uint16_t)(L[M1].t90 > L[M2].t90 ? L[M1].t90 - L[M2].t90
                                                : L[M2].t90 - L[M1].t90) : 0;

    print_P(PSTR("  t90 difference between wheels: "));
    print_u32(skew);
    print_P(PSTR(" ms\r\n"));

    check(PSTR("10. both reach 90% within the 1 s log"), ok);
    check(PSTR("10. wheels reach speed within 20 ms of each other"),
          ok && skew <= 20);

    launch_csv(3);
    wait_stopped(3);
}

/* 11. Everything the race firmware needs, ready to paste. */
static void print_summary(void)
{
    uint8_t m;

    print_header(PSTR("11. SUMMARY (paste into config.h)"));

    print_P(PSTR("#define PWM_FREQ_HZ        "));
    print_u32(pwmf[pwm_idx].hz);
    print_P(PSTR("\r\n#define WHEEL_D_MM         "));
    print_f(WHEEL_D_MM, 1);
    nl();

    for (m = 0; m < 2; m++)
    {
        print_P(PSTR("/* "));
        print_m(m);
        print_P(motor_ok[m] ? PSTR(" */\r\n") : PSTR(": NOT TESTED (failed spin check) */\r\n"));

        print_P(PSTR("#define ENC_SIGN_"));
        print_m(m);
        print_P(PSTR("         "));
        print_i32(enc_sign[m]);
        print_P(enc_b_ok[m] ? PSTR("") : PSTR("    /* UNVERIFIED: channel B failed */"));
        print_P(PSTR("\r\n#define WHEEL_CPR_"));
        print_m(m);
        print_P(PSTR("        "));
        print_f(cpr[m], 1);
        print_P(PSTR("    /* encoder counts per wheel turn (x2) */\r\n"));

        if (!motor_ok[m])
        {
            continue;
        }

        print_P(PSTR("#define DUTY_START_"));
        print_m(m);
        print_P(PSTR("       "));
        print_u32(res[m].duty_start);
        print_P(PSTR("    /* 0.1%: breaks away from standstill */\r\n"
                  "#define DUTY_STOP_"));
        print_m(m);
        print_P(PSTR("        "));
        print_u32(res[m].duty_stop);
        print_P(PSTR("    /* 0.1%: lowest that keeps it turning */\r\n"
                  "#define RPM_PER_DUTY_"));
        print_m(m);
        print_P(PSTR("     "));
        print_f(res[m].slope, 4);
        print_P(PSTR("  /* rpm per 0.1% duty (fit) */\r\n"
                  "#define RPM_OFFSET_"));
        print_m(m);
        print_P(PSTR("       "));
        print_f(res[m].icpt, 1);
        print_P(PSTR("\r\n#define TOP_RPM_"));
        print_m(m);
        print_P(PSTR("          "));
        print_f(res[m].top_rpm, 0);
        print_P(PSTR("    /* no load, solo */\r\n#define TRIM_"));
        print_m(m);
        print_P(PSTR("             "));
        print_f(trim[m], 3);
        print_P(PSTR("\r\n/* launch: t63 "));
        print_u32(res[m].launch.t63);
        print_P(PSTR(" ms, t90 "));
        print_u32(res[m].launch.t90);
        print_P(PSTR(" ms, peak "));
        print_f(res[m].launch.peak_ma, 0);
        print_P(PSTR(" mA, no-load "));
        print_f(res[m].noload_ma, 0);
        print_P(PSTR(" mA, coast "));
        print_u32(res[m].coast_ms);
        print_P(PSTR(" ms */\r\n"));
    }

    print_P(PSTR("/* All no-load (wheels in the air). Feed-forward:\r\n"
              "   duty = (rpm - RPM_OFFSET) / RPM_PER_DUTY, at least\r\n"
              "   DUTY_STOP, then x TRIM for the faster motor. */\r\n"));
}

/* Why the chip last reset. A brown-out after the dual launch
 * means the LiPo / wiring sags when both motors start. */
static void print_reset_cause(uint8_t mcusr)
{
    print_P(PSTR("Last reset: "));

    if (mcusr & (1 << PORF))
    {
        print_P(PSTR("power on"));     /* BORF is often set too */
    }
    else if (mcusr & (1 << BORF))
    {
        print_P(PSTR("BROWN-OUT (supply dipped below 2.7 V - if this follows\r\n"
                  "a launch, the 5 V rail sags when the motors start)"));
    }
    else if (mcusr & (1 << WDRF))
    {
        print_P(PSTR("watchdog"));
    }
    else if (mcusr & (1 << EXTRF))
    {
        print_P(PSTR("reset pin / programmer"));
    }
    else
    {
        print_P(PSTR("unknown"));
    }

    nl();
}


/* ============================================================
 * MAIN
 * ============================================================ */

int main(void)
{
    uint8_t mcusr = MCUSR;

    MCUSR = 0;
    wdt_disable();

    motors_init();      /* first: drivers OFF as early as possible */
    timer2_init();
    uart_init();
    button_init();
    encoders_init();
    adc_init();

    sei();

    print_header(PSTR("TACHYON MOTOR + ENCODER TEST"));
    print_P(PSTR("2x BTS7960, 2x JGA25-371 500 rpm, wheel 65 mm\r\n"));
    print_reset_cause(mcusr);

    boot_check();

    print_P(PSTR("Drivers off. LIFT THE WHEELS, then press the button.\r\n"
              "While a motor runs, press the button to STOP.\r\n"));

    button_wait();

    test_idle_noise();
    test_hand_turn(M1);
    test_hand_turn(M2);
    test_current_zero();

    print_P(PSTR("\r\nHands off the wheels. Press the button to start the\r\n"
              "motors.\r\n"));
    button_wait();

    test_spin(M1);
    test_spin(M2);
    test_pwm_freq();
    test_one_motor(M1);
    test_one_motor(M2);
    test_both();

    motors_off();
    print_summary();

    print_P(PSTR("\r\nRESULT: "));
    print_u32(tests_passed);
    print_P(PSTR(" passed, "));
    print_u32(tests_failed);
    print_P(PSTR(" failed\r\n"
              "Touch both BTS7960 heatsinks now: warm is fine, too hot\r\n"
              "to hold means a lower PWM frequency or more cooling.\r\n"));
=======

/* ---------- test ---------- */

static void led(uint8_t on)
{
    if (on) PORTD |= (1 << PD7); else PORTD &= ~(1 << PD7);
}

static void stop(const char *why)
{
    motor_set(0);
    led(0);
    printf("STOPPED: %s\n", why);
>>>>>>> 0343d4bfb09718728dda1181372ea4ba23abb827

    while (1)
    {
        /* parked */
    }
}

int main(void)
{
    static const uint8_t duty[4] = { 64, 128, 192, 255 };
    counts_t c;
    uint8_t i;

    motor_init();       /* first: motor off as early as possible */
    uart_init();
    encoder_init();
    button_init();
    DDRD |= (1 << PD7);     /* LED */
    sei();

    printf("\n=== TACHYON SINGLE MOTOR TEST ===\n");
    printf("Lift the wheel, then press the button to start.\n");
    button_wait();
    led(1);

    /* 1. Motor off: nothing may turn */
    count_one_second(&c);
    printf("Motor off: C1 %lu, C2 %lu pulses/s\n", c.a, c.b);

    if (c.a + c.b > 5)
    {
        stop("wheel turns while off (driver logic inverted or MOSFET shorted)");
    }

    /* 2. Speed at each PWM step */
    for (i = 0; i < 4; i++)
    {
        motor_set(duty[i]);
        _delay_ms(1000);    /* let the speed settle */
        count_one_second(&c);

        printf("PWM %3u%%: C1 %5lu, C2 %5lu pulses/s = %5lu rpm (motor shaft), %s\n",
               (unsigned)(duty[i] * 100U / 255U), c.a, c.b,
               c.a * 60UL / ENC_PPR,
               c.a == 0 ? "-" : (c.b_high * 2 > c.a ? "C2 leads C1" : "C1 leads C2"));

        /* Both phases see the same magnets: their counts must match */
        if (c.a > 20 && (c.b * 10 < c.a * 9 || c.b * 10 > c.a * 11))
        {
            printf("  !! C1 and C2 differ by more than 10%%: check the C2 wire\n");
        }

        /* No pulses at 50 %+ = stalled or encoder missing:
         * stop before the MOSFET cooks */
        if (c.a == 0 && duty[i] >= 128)
        {
            stop("no C1 pulses (motor not turning or encoder not wired)");
        }
    }

    /* 3. Off again: must coast to a stop */
    motor_set(0);
    _delay_ms(2000);
    count_one_second(&c);

    printf("Motor off again: C1 %lu, C2 %lu pulses/s -> %s\n",
           c.a, c.b, (c.a + c.b) == 0 ? "stopped, OK" : "STILL TURNING");

    printf("Done.\n");
    led(0);

    while (1)
    {
        /* finished */
    }

    return 0;
}
