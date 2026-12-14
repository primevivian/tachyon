/*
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
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdio.h>

#define ENC_PPR 11UL    /* encoder pulses per motor-shaft revolution */

static volatile uint32_t pulses_a = 0;      /* C1 rising edges */
static volatile uint32_t pulses_b = 0;      /* C2 rising edges */
static volatile uint32_t b_high_at_a = 0;   /* C1 rose while C2 was high */

ISR(INT0_vect)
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

static void motor_set(uint8_t duty)
{
    OCR1A = duty;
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
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD |= (1 << PD2) | (1 << PD3);       /* pull-ups */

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


/* ---------- start button (D4 to GND) ---------- */

static void button_init(void)
{
    DDRD &= ~(1 << PD4);
    PORTD |= (1 << PD4);    /* pull-up: reads LOW when pressed */
}

/* Waits for a press, then for the release (20 ms debounce each). */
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
