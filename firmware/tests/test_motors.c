/*
 * ============================================================
 * TACHYON - MOTOR DRIVER SMOKE TEST (MOSFET low-side, 2x JGA25-371)
 *
 * !! LIFT THE WHEELS OFF THE GROUND BEFORE STARTING !!
 * !! Press the button at any time while a motor runs to STOP !!
 * !! Put a fuse (3-5 A) in the battery + lead for the first run !!
 *
 * Goal: check the new driver will not cook itself. Not a full
 * motor characterisation - just "does it switch, does it stop,
 * does it survive a launch".
 *
 * Board: Arduino Uno (ATmega328P, 16 MHz), flashed as plain C.
 * Output: Arduino Serial Monitor, 115200 baud.
 *
 * Driver, per motor
 *   Uno PWM pin -> base resistor -> NPN (emitter to GND)
 *   NPN collector -> MOSFET gate, gate pull-up to +11.1 V
 *   MOSFET source -> GND, drain -> motor M-
 *   Motor M+ -> +11.1 V (LiPo)
 *   Schottky across the motor: STRIPE (cathode) to +11.1 V,
 *   other end (anode) to the drain / motor M-.
 *   (Diode the wrong way round = dead short through the MOSFET
 *   the moment it turns on. Check it before powering up.)
 *
 *   This single-NPN stage INVERTS: Uno pin HIGH -> NPN on ->
 *   gate pulled to 0 V -> motor OFF. The sketch handles that
 *   with MOTOR_PWM_INVERTED, and the boot check below flips it
 *   automatically if it is set wrong.
 *
 *   Boot hazard of the inverting stage: while the Uno is in
 *   reset / the bootloader, its pins float, the NPN is off and
 *   the gate is pulled up -> motors FULL ON for ~1 s. Fix: a
 *   10k from each PWM pin to +5 V (pin side of the base
 *   resistor), or plug the motor battery in after the Uno boots.
 *
 * Wiring
 *   M1 driver -> D9  (OC1A)      M2 driver -> D10 (OC1B)
 *   M1 encoder C1 (A) -> D2 (INT0)
 *   M2 encoder C1 (A) -> D3 (INT1)
 *   Encoder C2 (B) is not used by this test.
 *   Encoder VCC / GND -> 5 V / GND
 *   Button: D4 to GND (internal pull-up)
 *   D7: 1 Hz blinking LED (project requirement)
 *   All grounds common: LiPo -, MOSFET sources, 7805, Uno.
 *
 * Sequence
 *   Boot: motors commanded OFF must not turn (catches inverted
 *         logic, shorted MOSFET). Runs BEFORE the button wait.
 *   Press the button, then:
 *   0. Encoder noise, motors off
 *   For each motor:
 *     1. Spin-up at 50%: encoder must count, else motor skipped
 *     2. PWM 25/50/75/100%: speed must follow PWM (MOSFET is
 *        really switching, not stuck on or half on)
 *     3. Encoder clean during PWM (no switching noise)
 *     4. The other motor's encoder stays still
 *     5. Turns off: coasts to a stop
 *   Both motors:
 *     6. Heat soak: 15 s at 50% then 5 s at 100%, supply sag
 *     7. Launch: 0 -> 100% instantly (real race start)
 *     8. Touch the MOSFETs / transistors
 * ============================================================
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <stdint.h>


/* ============================================================
 * SETTINGS
 * ============================================================ */

/* 1 = Uno pin HIGH turns the motor OFF (single NPN gate driver).
 * 0 = Uno pin HIGH turns the motor ON. */
#define MOTOR_PWM_INVERTED  1

/* Channel A rising edges per MOTOR-shaft revolution. */
#define ENC_PPR             11.0f

/* Two edges closer than this are counted as a glitch. A real
 * edge at full speed is several hundred us apart. */
#define ENC_GLITCH_US       50UL

/* A wheel counts as stopped after this long without an edge. */
#define STOP_GAP_MS         100UL
#define STOP_WAIT_MS        3000UL

/* Stall guard: driven at >= STALL_PWM with no encoder edge for
 * STALL_MS -> everything off. A stalled motor draws its full
 * stall current through the MOSFET, so this is the main
 * protection while testing. */
#define STALL_PWM           100
#define STALL_MS            700UL

/* Motor PWM (Timer1, 8-bit phase correct).
 *   (1 << CS11) | (1 << CS10) -> 16 MHz / 64 / 510 =  490 Hz
 *   (1 << CS11)               -> 16 MHz /  8 / 510 = 3.9 kHz
 * The gate is charged through the pull-up resistor, which is
 * slow (a 10k pull-up on a big MOSFET is tens of us). During
 * that time the MOSFET is half on and heats up, once per PWM
 * period, so FEWER periods per second = cooler MOSFET.
 * Start at 490 Hz. Only go higher with a small gate pull-up
 * (~1k) and a logic-level / low gate charge MOSFET. */
#define MOTOR_PWM_CLOCK     ((1 << CS11) | (1 << CS10))

#define M1      0
#define M2      1


/* ============================================================
 * 1 MS TICK + 1 HZ LED (Timer2 CTC, toggles D7 every 500 ms)
 * ============================================================ */

static volatile uint32_t ms_ticks = 0;

static void timer2_init(void)
{
    DDRD |= (1 << PD7);

    /* CTC, 16 MHz / 64 / 250 = 1 kHz; TCNT2 steps are 4 us */
    TCCR2A = (1 << WGM21);
    OCR2A = 249;
    TCCR2B = (1 << CS22);
    TIMSK2 = (1 << OCIE2A);
}

ISR(TIMER2_COMPA_vect)
{
    static uint16_t count = 0;

    ms_ticks++;

    if (++count >= 500)
    {
        PIND = (1 << PD7);
        count = 0;
    }
}

static uint32_t millis(void)
{
    uint32_t t;
    uint8_t sreg = SREG;

    cli();
    t = ms_ticks;
    SREG = sreg;

    return t;
}

/* Microseconds, 4 us resolution. Interrupts must be OFF. */
static uint32_t micros_noint(void)
{
    uint32_t ms = ms_ticks;
    uint8_t t = TCNT2;

    /* Compare match happened but its ISR has not run yet */
    if ((TIFR2 & (1 << OCF2A)) && t < 125)
    {
        ms++;
    }

    return ms * 1000UL + (uint32_t)t * 4UL;
}


/* ============================================================
 * SERIAL OUTPUT
 * ============================================================ */

static void uart_init(void)
{
    /* 16 MHz / (8 * (16 + 1)) = 117647 baud (+2.1%) */
    UCSR0A = (1 << U2X0);
    UBRR0 = 16;
    UCSR0B = (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0)))
    {
        /* wait */
    }

    UDR0 = c;
}

/* Prints a string stored in flash (PSTR / PGM_P). */
static void print_P(PGM_P s)
{
    char c;

    while ((c = (char)pgm_read_byte(s++)) != '\0')
    {
        uart_putc(c);
    }
}

static void print_u32(uint32_t v)
{
    char buf[10];
    uint8_t i = 0;

    do
    {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    } while (v);

    while (i)
    {
        uart_putc(buf[--i]);
    }
}

/* Float with 1 decimal. */
static void print_f(float v)
{
    uint32_t scaled;

    if (v < 0.0f)
    {
        uart_putc('-');
        v = -v;
    }

    scaled = (uint32_t)(v * 10.0f + 0.5f);

    print_u32(scaled / 10);
    uart_putc('.');
    uart_putc((char)('0' + scaled % 10));
}

static void print_header(PGM_P title)
{
    print_P(PSTR("\r\n==============================\r\n "));
    print_P(title);
    print_P(PSTR("\r\n==============================\r\n"));
}

static uint8_t tests_passed = 0;
static uint8_t tests_failed = 0;

/* Prints "[PASS] name" or "[FAIL] name" and keeps a tally. */
static uint8_t check(PGM_P name, uint8_t pass)
{
    print_P(pass ? PSTR("[PASS] ") : PSTR("[FAIL] "));
    print_P(name);
    print_P(PSTR("\r\n"));

    if (pass)
    {
        tests_passed++;
    }
    else
    {
        tests_failed++;
    }

    return pass;
}


/* ============================================================
 * BUTTON (D4 to GND, internal pull-up)
 * ============================================================ */

static void button_init(void)
{
    DDRD &= ~(1 << PD4);
    PORTD |= (1 << PD4);
}

static uint8_t button_down(void)
{
    return !(PIND & (1 << PD4));
}


/* ============================================================
 * MOTORS
 *
 * Timer1 drives D9 / D10 directly. For an inverting driver the
 * timer runs in inverting mode, so OCR1x is always "motor duty"
 * (0 = off, 255 = full) whatever the driver polarity. At 0 and
 * 255 the pin is held constant: no stray pulses when off.
 *
 * Low-side switch: forward only, no braking. Off = coast, the
 * Schottky carries the motor current while it dies away.
 * ============================================================ */

static uint8_t pwm_inverted = MOTOR_PWM_INVERTED;
static uint8_t motor_pwm[2];
static uint32_t run_since[2];   /* millis() when pwm reached STALL_PWM */

static void pwm_mode_apply(void)
{
    uint8_t a = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM10);

    if (pwm_inverted)
    {
        a |= (1 << COM1A0) | (1 << COM1B0);
    }

    TCCR1A = a;
}

static void motors_init(void)
{
    /* Pins to the OFF level BEFORE they become outputs */
    if (pwm_inverted)
    {
        PORTB |= (1 << PB1) | (1 << PB2);
    }
    else
    {
        PORTB &= ~((1 << PB1) | (1 << PB2));
    }

    DDRB |= (1 << PB1) | (1 << PB2);

    OCR1A = 0;
    OCR1B = 0;

    pwm_mode_apply();
    TCCR1B = MOTOR_PWM_CLOCK;
}

static void motor_set(uint8_t m, uint8_t pwm)
{
    if (m == M1) OCR1A = pwm; else OCR1B = pwm;

    /* Stall guard timer starts when the drive reaches STALL_PWM */
    if (pwm >= STALL_PWM && motor_pwm[m] < STALL_PWM)
    {
        run_since[m] = millis();
    }

    motor_pwm[m] = pwm;
}

static void motors_off(void)
{
    motor_set(M1, 0);
    motor_set(M2, 0);
}


/* ============================================================
 * ENCODERS (channel A only, both edges on INT0 / INT1)
 * ============================================================ */

typedef struct
{
    uint32_t rises;
    uint32_t falls;
    uint32_t glitches;
    uint32_t last_us;
    uint32_t last_ms;
} enc_t;

static volatile enc_t enc[2];

static inline void enc_edge(volatile enc_t *e, uint8_t a_high)
{
    uint32_t now = micros_noint();

    if (now - e->last_us < ENC_GLITCH_US)
    {
        e->glitches++;
    }

    e->last_us = now;
    e->last_ms = ms_ticks;

    if (a_high)
    {
        e->rises++;
    }
    else
    {
        e->falls++;
    }
}

ISR(INT0_vect)
{
    enc_edge(&enc[M1], (PIND >> PD2) & 1);
}

ISR(INT1_vect)
{
    enc_edge(&enc[M2], (PIND >> PD3) & 1);
}

static void encoders_init(void)
{
    DDRD &= ~((1 << PD2) | (1 << PD3));
    PORTD |= (1 << PD2) | (1 << PD3);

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
    out->rises    = enc[m].rises;
    out->falls    = enc[m].falls;
    out->glitches = enc[m].glitches;
    out->last_us  = enc[m].last_us;
    out->last_ms  = enc[m].last_ms;
    SREG = sreg;
}

static uint32_t enc_rises(uint8_t m)
{
    enc_t s;

    enc_snap(m, &s);

    return s.rises;
}

static uint32_t enc_edges(uint8_t m)
{
    enc_t s;

    enc_snap(m, &s);

    return s.rises + s.falls;
}

static uint8_t motor_stalled(uint8_t m)
{
    uint32_t last;
    uint8_t sreg;

    if (motor_pwm[m] < STALL_PWM)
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


/* ============================================================
 * SAFETY + WAITING
 * ============================================================ */

static void halt(PGM_P why)
{
    motors_off();
    print_P(PSTR("\r\n!! STOPPED: "));
    print_P(why);
    print_P(PSTR("\r\n!! Reset the board to run again.\r\n"));

    while (1)
    {
        /* parked; the 1 Hz LED keeps blinking from the ISR */
    }
}

/* Called from every wait loop: button = emergency stop while a
 * motor is driven, and the stall guard. */
static void service(void)
{
    static uint32_t last = 0;
    static uint8_t held = 0;
    uint32_t now = millis();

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

    if (held >= 10 && (motor_pwm[M1] || motor_pwm[M2]))
    {
        halt(PSTR("button pressed"));
    }

    if (motor_stalled(M1))
    {
        halt(PSTR("M1 stalled: driven but no encoder edges (jammed wheel,\r\n"
                  "   dead encoder, or the MOSFET is not turning on)"));
    }

    if (motor_stalled(M2))
    {
        halt(PSTR("M2 stalled: driven but no encoder edges (jammed wheel,\r\n"
                  "   dead encoder, or the MOSFET is not turning on)"));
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
static void button_wait(void)
{
    uint8_t stable = 0;

    while (stable < 20)
    {
        delay_ms(1);
        stable = button_down() ? (uint8_t)(stable + 1) : 0;
    }

    stable = 0;

    while (stable < 20)
    {
        delay_ms(1);
        stable = button_down() ? 0 : (uint8_t)(stable + 1);
    }
}

/* Soft start: ramps from the current PWM to `to` in ~200 ms, so
 * the MOSFET does not take the full stall current at once. */
static void motor_ramp(uint8_t m, uint8_t to)
{
    while (motor_pwm[m] != to)
    {
        uint8_t p = motor_pwm[m];

        if (p < to)
        {
            p = (uint8_t)((to - p > 5) ? p + 5 : to);
        }
        else
        {
            p = (uint8_t)((p - to > 5) ? p - 5 : to);
        }

        motor_set(m, p);
        delay_ms(4);
    }
}

/* Rising edges per second over `ms` (motor already running). */
static float rate(uint8_t m, uint32_t ms)
{
    uint32_t c0 = enc_rises(m);

    delay_ms(ms);

    return (float)(enc_rises(m) - c0) * 1000.0f / (float)ms;
}

/* Waits until the wheel stops. 1 = stopped within STOP_WAIT_MS. */
static uint8_t wait_stopped(uint8_t m)
{
    uint32_t start = millis();
    enc_t s;

    do
    {
        service();
        enc_snap(m, &s);

        if ((uint32_t)(millis() - s.last_ms) >= STOP_GAP_MS)
        {
            return 1;
        }
    } while ((uint32_t)(millis() - start) < STOP_WAIT_MS);

    return 0;
}

static void print_speed(float cps)
{
    print_f(cps);
    print_P(PSTR(" cnt/s ("));
    print_u32((uint32_t)(cps * 60.0f / ENC_PPR + 0.5f));
    print_P(PSTR(" motor rpm)"));
}


/* ============================================================
 * TESTS
 * ============================================================ */

/* Edges on both encoders over `ms`, nobody touching anything. */
static uint32_t movement(uint32_t ms)
{
    uint32_t a = enc_edges(M1) + enc_edges(M2);

    delay_ms(ms);

    return enc_edges(M1) + enc_edges(M2) - a;
}

/* Boot: with the motors commanded OFF nothing may turn. If it
 * does, the driver polarity is the other way round: flip it and
 * check again. If it still turns, the MOSFET is shorted or its
 * gate is stuck high and only unplugging the battery helps. */
static void boot_off_check(void)
{
    if (movement(500) < 5)
    {
        return;
    }

    print_P(PSTR("\r\n!! Motor turning while commanded OFF - flipping the\r\n"
              "!! driver polarity...\r\n"));

    pwm_inverted = !pwm_inverted;
    pwm_mode_apply();

    delay_ms(1500);    /* coast down */

    if (movement(500) >= 5)
    {
        halt(PSTR("motor turns whatever the pin does. A MOSFET is shorted\r\n"
                  "   drain-source, or its gate never gets pulled low\r\n"
                  "   (NPN dead / not wired). UNPLUG THE BATTERY NOW."));
    }

    print_P(pwm_inverted
        ? PSTR("!! Stopped. Your driver IS inverting: set MOTOR_PWM_INVERTED 1\r\n")
        : PSTR("!! Stopped. Your driver is NOT inverting: set MOTOR_PWM_INVERTED 0\r\n"));
    print_P(PSTR("!! (here and in the main firmware). Continuing with the fix.\r\n"));

    tests_failed++;
}

/* 0. Nothing should count while both motors are off. */
static void test_idle_noise(void)
{
    uint32_t n;

    print_header(PSTR("0. MOTORS OFF"));
    print_P(PSTR("Do not touch the wheels for 2 s.\r\n"));

    n = movement(2000);

    print_P(PSTR("  encoder edges: "));
    print_u32(n);
    print_P(PSTR("\r\n"));

    check(PSTR("motors stay off, encoders silent"), n == 0);
}

static float full_cps[2];   /* solo speed at PWM 255 */

static void test_one_motor(uint8_t m)
{
    static const uint8_t sweep[4] = { 64, 128, 192, 255 };
    uint8_t other = (m == M1) ? M2 : M1;
    enc_t s0, s1;
    uint32_t o0, o1, imbalance;
    float r[4];
    uint8_t i;

    print_header(m == M1 ? PSTR("MOTOR 1 (D9)") : PSTR("MOTOR 2 (D10)"));

    enc_snap(m, &s0);
    o0 = enc_edges(other);

    /* --- 1. Spin-up at 50%: never sit in a stall --- */
    motor_ramp(m, 128);
    delay_ms(400);

    if (!check(PSTR("1. wheel turns at 50% PWM"), enc_rises(m) - s0.rises >= 10))
    {
        motors_off();
        print_P(PSTR("  No pulses: check battery to motor M+, drain to M-,\r\n"
                  "  source to GND, gate pull-up to +11.1 V, common GND,\r\n"
                  "  encoder VCC/GND/C1. Skipping this motor.\r\n"));
        delay_ms(1000);
        return;
    }

    /* --- 2. PWM sweep --- */
    for (i = 0; i < 4; i++)
    {
        motor_ramp(m, sweep[i]);
        delay_ms(500);
        r[i] = rate(m, 1000);

        print_P(PSTR("  PWM "));
        print_u32((uint32_t)sweep[i] * 100UL / 255UL);
        print_P(PSTR("%: "));
        print_speed(r[i]);
        print_P(PSTR("\r\n"));
    }

    full_cps[m] = r[3];

    check(PSTR("2. speed rises with PWM"),
          r[1] > r[0] && r[2] > r[1] && r[3] > r[2]);

    /* Stuck-on / half-on MOSFET: 25% would run nearly as fast
     * as 100%, because the gate never fully turns off */
    if (!check(PSTR("2. 25% is well below 100% (MOSFET really switches off)"),
               r[0] < r[3] * 0.6f))
    {
        print_P(PSTR("  -> gate turns off too slowly: lower MOTOR_PWM_CLOCK,\r\n"
                  "     smaller gate pull-up, check the NPN base resistor\r\n"));
    }

    /* --- 3. Encoder signal clean while PWM switches --- */
    enc_snap(m, &s1);
    imbalance = (s1.rises - s0.rises) > (s1.falls - s0.falls)
              ? (s1.rises - s0.rises) - (s1.falls - s0.falls)
              : (s1.falls - s0.falls) - (s1.rises - s0.rises);

    print_P(PSTR("  glitches "));
    print_u32(s1.glitches - s0.glitches);
    print_P(PSTR(", rise/fall mismatch "));
    print_u32(imbalance);
    print_P(PSTR("\r\n"));

    if (!check(PSTR("3. encoder clean (no switching noise)"),
               s1.glitches == s0.glitches && imbalance <= 2))
    {
        print_P(PSTR("  -> MOSFET switching noise on the encoder wire: keep\r\n"
                  "     motor wires away from C1, add 100 nF across the motor\r\n"));
    }

    /* --- 4. Other encoder must not see this motor --- */
    o1 = enc_edges(other);

    check(PSTR("4. other wheel stays still (drivers not crossed)"), o1 - o0 < 5);

    /* --- 5. Turns off --- */
    motor_set(m, 0);

    check(PSTR("5. motor turns off and coasts to a stop"), wait_stopped(m));

    delay_ms(300);
}

static void test_both(void)
{
    uint32_t l0, r0, t0;
    float lr, rr;
    uint8_t up1 = 0, up2 = 0;

    print_header(PSTR("BOTH MOTORS"));

    /* Never power a motor that failed its own test */
    if (full_cps[M1] <= 0.0f || full_cps[M2] <= 0.0f)
    {
        print_P(PSTR("  Skipped: a motor failed its own test.\r\n"));
        return;
    }

    /* --- 6. Heat soak --- */
    print_P(PSTR("  15 s at 50% (worst case for switching heat)...\r\n"));
    motor_ramp(M1, 128);
    motor_ramp(M2, 128);
    delay_ms(15000);

    print_P(PSTR("  5 s at 100%...\r\n"));
    motor_ramp(M1, 255);
    motor_ramp(M2, 255);
    delay_ms(2000);

    l0 = enc_rises(M1);
    r0 = enc_rises(M2);
    delay_ms(3000);
    lr = (float)(enc_rises(M1) - l0) / 3.0f;
    rr = (float)(enc_rises(M2) - r0) / 3.0f;

    motors_off();

    print_P(PSTR("  M1 "));
    print_speed(lr);
    print_P(PSTR("  = "));
    print_u32((uint32_t)(lr * 100.0f / full_cps[M1] + 0.5f));
    print_P(PSTR("% of solo\r\n  M2 "));
    print_speed(rr);
    print_P(PSTR("  = "));
    print_u32((uint32_t)(rr * 100.0f / full_cps[M2] + 0.5f));
    print_P(PSTR("% of solo\r\n"));

    check(PSTR("6. both at 100% together, no supply sag (> 80% of solo)"),
          lr > full_cps[M1] * 0.8f && rr > full_cps[M2] * 0.8f);

    wait_stopped(M1);
    wait_stopped(M2);
    delay_ms(500);

    /* --- 7. Launch: no soft start, like the real race start.
     * This is the biggest current spike the driver will see. */
    print_P(PSTR("  LAUNCH: 0 -> 100% instantly. If the board resets here,\r\n"
              "  the supply sags at launch (Uno brown-out).\r\n"));

    t0 = millis();
    motor_set(M1, 255);
    motor_set(M2, 255);

    while ((uint32_t)(millis() - t0) < 1500 && !(up1 && up2))
    {
        if (!up1 && rate(M1, 50) >= full_cps[M1] * 0.9f) up1 = 1;
        if (!up2 && rate(M2, 50) >= full_cps[M2] * 0.9f) up2 = 1;
    }

    t0 = millis() - t0;
    delay_ms(500);
    motors_off();

    print_P(PSTR("  reached 90% speed in "));
    print_u32(t0);
    print_P(PSTR(" ms\r\n"));

    check(PSTR("7. launch: both up to speed within 1.5 s"), up1 && up2);

    wait_stopped(M1);
    wait_stopped(M2);

    /* --- 8. Heat (can only be checked by hand) --- */
    print_P(PSTR("\r\n  8. NOW touch each MOSFET and transistor (battery still in,\r\n"
              "  motors off):\r\n"
              "     cool / warm       -> fine\r\n"
              "     hot, can hold it  -> ok for drag runs, marginal for more\r\n"
              "     can't hold it     -> gate drive too slow or MOSFET not fully\r\n"
              "                          on: smaller gate pull-up, lower PWM\r\n"
              "                          frequency, or a logic-level MOSFET\r\n"
              "     Schottky hot      -> normal-ish at 50%, it carries the\r\n"
              "                          current while the MOSFET is off\r\n"));
}


/* ============================================================
 * MAIN
 * ============================================================ */

int main(void)
{
    motors_init();      /* first: motors OFF as early as possible */
    timer2_init();
    uart_init();
    button_init();
    encoders_init();

    sei();

    print_header(PSTR("TACHYON MOSFET DRIVER TEST"));

    boot_off_check();

    print_P(PSTR("Motors off and still. Lift the wheels, then press the\r\n"
              "button. While a motor runs, press the button to STOP.\r\n"));

    button_wait();

    test_idle_noise();
    test_one_motor(M1);
    test_one_motor(M2);
    test_both();

    print_P(PSTR("\r\nRESULT: "));
    print_u32(tests_passed);
    print_P(PSTR(" passed, "));
    print_u32(tests_failed);
    print_P(PSTR(" failed\r\n"));

    if (tests_failed == 0)
    {
        print_P(PSTR("Driver looks safe. Check the heat (step 8) before racing.\r\n"));
    }

    motors_off();

    while (1)
    {
        /* done; the 1 Hz LED keeps blinking */
    }

    return 0;
}
