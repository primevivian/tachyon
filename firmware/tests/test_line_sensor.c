/*
 * ============================================================
 * TACHYON - LINE SENSOR TEST (Waveshare 12223, 5 channels)
 *
 * Tests all 5 channels, even if the race firmware ends up using
 * only the centre 3 (IR2-IR4).
 *
 * Board: ATmega328P, 16 MHz crystal, plain C (avr-libc only).
 * Build + flash: make flash T=test_line_sensor
 * Output: serial monitor at 115200 baud (make monitor).
 *
 * Wiring (docs/pinout.tex, channels numbered left to right,
 * looking from behind the car, sensor facing down)
 *   IR1 (outer left)  -> A6  (ADC6, TQFP chip only)
 *   IR2               -> A0
 *   IR3 (centre)      -> A3
 *   IR4               -> A2
 *   IR5 (outer right) -> A7  (ADC7, TQFP chip only)
 *   VCC -> 5 V, GND -> GND
 *   Button: D4 to GND (internal pull-up)
 *   D7: 1 Hz blinking LED (project requirement)
 *   Motor drivers: EN (D5/D6), RPWM (D9/D10) and LPWM (D11/D12)
 *   are driven LOW for safety.
 *
 * Note A3 is IR3 and A2 is IR4 (not in order on the chip).
 *
 * Sequence (each step waits for the button)
 *   1. Raw readings, 2 s: every channel alive, not stuck
 *   2. Background: hold the sensor over the track surface
 *      -> level and noise per channel
 *   3. Line: sweep the sensor across the line for 6 s
 *      -> contrast per channel, line darker or lighter
 *   4. Order: one slow pass from IR1 side to IR5 side
 *      -> channels see the line in order (wiring check)
 *   5. Read speed: time for one 5-channel read
 *   6. Live view: bars per channel + line position from all 5
 *      and from the centre 3. Runs until reset.
 *
 * Hold the sensor at the height it will have on the car: the
 * readings change a lot with height.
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

#define NCH             5

/* ADC channel for IR1..IR5 (left to right) */
static const uint8_t ch_adc[NCH] = { 6, 0, 3, 2, 7 };

/* A channel reading within this of 0 or 1023 is stuck. */
#define STUCK_MARGIN    5

/* Peak-to-peak noise allowed over a still surface. */
#define NOISE_MAX       30

/* Line vs background difference needed for a usable channel. */
#define CONTRAST_MIN    100

/* Line strength (0..1000 per channel, summed) below which the
 * line counts as lost in the live view. */
#define LOST_SUM        300

/* Floating-input check needs a reading at least this high. */
#define FLOAT_MIN       100

/* Test 4: a channel "saw" the line at this strength (0..1000). */
#define SEEN_STRENGTH   500

/* Top speed the read rate is compared against (no-load speed of
 * the 500 rpm motor on a 65 mm wheel). */
#define TOP_SPEED_MMS   1700UL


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

/* Microseconds, 4 us resolution. */
static uint32_t micros(void)
{
    uint32_t ms;
    uint8_t t;
    uint8_t sreg = SREG;

    cli();
    ms = ms_ticks;
    t = TCNT2;

    /* Compare match happened but its ISR has not run yet (TCNT2
     * already wrapped: low count, flag still set) */
    if ((TIFR2 & (1 << OCF2A)) && t < 125)
    {
        ms++;
    }

    SREG = sreg;

    return ms * 1000UL + (uint32_t)t * 4UL;
}

static void delay_ms(uint32_t ms)
{
    uint32_t start = millis();

    while ((uint32_t)(millis() - start) < ms)
    {
        /* wait */
    }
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

/* Right-aligned in `w` characters. */
static void print_u32_w(uint32_t v, uint8_t w)
{
    uint32_t t = v;
    uint8_t digits = 1;

    while (t >= 10)
    {
        t /= 10;
        digits++;
    }

    while (w > digits)
    {
        uart_putc(' ');
        w--;
    }

    print_u32(v);
}

static void nl(void)
{
    print_P(PSTR("\r\n"));
}

static void print_header(PGM_P title)
{
    print_P(PSTR("\r\n==============================\r\n "));
    print_P(title);
    print_P(PSTR("\r\n==============================\r\n"));
}

static uint8_t tests_passed = 0;
static uint8_t tests_failed = 0;

static uint8_t check(PGM_P name, uint8_t pass)
{
    print_P(pass ? PSTR("[PASS] ") : PSTR("[FAIL] "));
    print_P(name);
    nl();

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

/* "[PASS] IR3 <name>" */
static uint8_t check_ch(uint8_t i, PGM_P name, uint8_t pass)
{
    print_P(pass ? PSTR("[PASS] IR") : PSTR("[FAIL] IR"));
    uart_putc((char)('1' + i));
    uart_putc(' ');
    print_P(name);
    nl();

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


/* ============================================================
 * SAFETY: motor drivers off while this test runs
 * ============================================================ */

static void drivers_off(void)
{
    /* EN (D5, D6), RPWM (D9, D10), LPWM (D11, D12) all LOW */
    PORTD &= ~((1 << PD5) | (1 << PD6));
    DDRD |= (1 << PD5) | (1 << PD6);

    PORTB &= ~((1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4));
    DDRB |= (1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4);
}


/* ============================================================
 * ADC
 * ============================================================ */

static void adc_init(void)
{
    /* AVcc reference */
    ADMUX = (1 << REFS0);

    /* Enable, prescaler 128 -> 125 kHz (one read ~104 us) */
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

    /* Digital buffers off on the analog pins in use (ADC6/7 have
     * none). */
    DIDR0 = (1 << ADC0D) | (1 << ADC2D) | (1 << ADC3D);
}

static uint16_t adc_once(void)
{
    ADCSRA |= (1 << ADSC);

    while (ADCSRA & (1 << ADSC))
    {
        /* wait */
    }

    return ADC;
}

/* The first conversion after a channel change is thrown away:
 * the ADC's sample capacitor still holds part of the previous
 * channel's voltage when the source impedance is high. */
static uint16_t adc_read(uint8_t channel)
{
    ADMUX = (uint8_t)((1 << REFS0) | (channel & 0x0F));
    (void)adc_once();

    return adc_once();
}

/* Discharges the ADC sample capacitor on the internal 0 V input,
 * then reads `channel` ONCE. A driven input still reads its real
 * level; a floating one (wire off, or A6/A7 on a DIP chip) has
 * nothing to charge the capacitor and reads near 0. */
static uint16_t adc_after_gnd(uint8_t channel)
{
    ADMUX = (uint8_t)((1 << REFS0) | 0x0F);     /* 0 V (GND) */
    (void)adc_once();
    ADMUX = (uint8_t)((1 << REFS0) | (channel & 0x0F));

    return adc_once();
}

/* All 5 channels, IR1..IR5. */
static void read_all(uint16_t v[NCH])
{
    uint8_t i;

    for (i = 0; i < NCH; i++)
    {
        v[i] = adc_read(ch_adc[i]);
    }
}


/* ============================================================
 * CALIBRATION DATA
 * ============================================================ */

static uint16_t bg[NCH];        /* background (track surface) */
static uint16_t line_v[NCH];    /* reading over the line */
static uint8_t  usable[NCH];    /* enough contrast */


/* Line strength 0..1000: 0 = background, 1000 = on the line.
 * Works whichever way round (line lighter or darker). */
static uint16_t strength(uint8_t i, uint16_t v)
{
    int32_t span = (int32_t)line_v[i] - (int32_t)bg[i];
    int32_t pos = (int32_t)v - (int32_t)bg[i];
    int32_t s;

    if (!usable[i] || span == 0)
    {
        return 0;
    }

    s = pos * 1000L / span;

    if (s < 0)
    {
        s = 0;
    }

    if (s > 1000)
    {
        s = 1000;
    }

    return (uint16_t)s;
}

/* Weighted line position, channels first..last, 1000 per channel
 * pitch, centre channel IR3 = 0. 1 = line seen, 0 = lost. */
static uint8_t position(const uint16_t s[NCH], uint8_t first, uint8_t last,
                        int32_t *pos)
{
    int32_t num = 0;
    uint32_t den = 0;
    uint8_t i;

    for (i = first; i <= last; i++)
    {
        num += (int32_t)s[i] * ((int32_t)i - 2) * 1000L;
        den += s[i];
    }

    if (den < LOST_SUM)
    {
        return 0;
    }

    *pos = num / (int32_t)den;

    return 1;
}


/* ============================================================
 * TESTS
 * ============================================================ */

static void print_ch_row_head(void)
{
    print_P(PSTR("          IR1   IR2   IR3   IR4   IR5\r\n"));
}

static void print_row(PGM_P label, const uint16_t v[NCH])
{
    uint8_t i;

    print_P(label);

    for (i = 0; i < NCH; i++)
    {
        print_u32_w(v[i], 6);
    }

    nl();
}

/* Samples for `ms`, keeps min / max / mean per channel. */
static void sample_stats(uint32_t ms, uint16_t mn[NCH], uint16_t mx[NCH],
                         uint16_t mean[NCH])
{
    uint32_t sum[NCH] = { 0 };
    uint32_t n = 0, start = millis();
    uint16_t v[NCH];
    uint8_t i;

    for (i = 0; i < NCH; i++)
    {
        mn[i] = 1023;
        mx[i] = 0;
    }

    while ((uint32_t)(millis() - start) < ms)
    {
        read_all(v);
        n++;

        for (i = 0; i < NCH; i++)
        {
            sum[i] += v[i];

            if (v[i] < mn[i]) mn[i] = v[i];
            if (v[i] > mx[i]) mx[i] = v[i];
        }
    }

    for (i = 0; i < NCH; i++)
    {
        mean[i] = (uint16_t)(n ? sum[i] / n : 0);
    }
}

/* 1. Every channel gives a sensible voltage. */
static void test_raw(void)
{
    uint16_t mn[NCH], mx[NCH], mean[NCH], g[NCH];
    uint8_t i, ok;

    print_header(PSTR("1. RAW READINGS"));
    print_P(PSTR("Sensor anywhere, 2 s...\r\n"));

    sample_stats(2000, mn, mx, mean);

    print_ch_row_head();
    print_row(PSTR("  mean  "), mean);
    print_row(PSTR("  min   "), mn);
    print_row(PSTR("  max   "), mx);

    for (i = 0; i < NCH; i++)
    {
        g[i] = adc_after_gnd(ch_adc[i]);
    }

    print_row(PSTR("  0V->  "), g);

    for (i = 0; i < NCH; i++)
    {
        /* A floating input copies the previous channel, so it can
         * look alive: the read right after 0 V gives it away. */
        if (mean[i] >= FLOAT_MIN)
        {
            if (!check_ch(i, PSTR("driven, not floating (holds its level after 0 V)"),
                          g[i] * 2 >= mean[i]))
            {
                print_P(i == 0 || i == 4
                        ? PSTR("  -> IR1/IR5 are on A6/A7, which only exist on the\r\n"
                               "     TQFP chip. On a DIP chip move them to free pins.\r\n")
                        : PSTR("  -> signal wire not connected.\r\n"));
            }
        }
        else
        {
            print_P(PSTR("  IR"));
            uart_putc((char)('1' + i));
            print_P(PSTR(" reads too low to check for floating; repeat\r\n"
                      "  with the sensor over a light surface.\r\n"));
        }

        ok = mean[i] > STUCK_MARGIN && mean[i] < 1023 - STUCK_MARGIN;

        if (!check_ch(i, PSTR("not stuck at 0 V or 5 V"), ok))
        {
            if (i == 0 || i == 4)
            {
                print_P(PSTR("  -> IR1/IR5 are on A6/A7, which only exist on the\r\n"
                          "     TQFP chip. On a DIP chip move them to free pins.\r\n"));
            }
            else
            {
                print_P(PSTR("  -> check VCC 5 V, GND and the signal wire.\r\n"));
            }
        }
    }
}

/* 2. Over the track surface: level and noise. */
static void test_background(void)
{
    uint16_t mn[NCH], mx[NCH];
    uint8_t i;

    print_header(PSTR("2. BACKGROUND"));
    print_P(PSTR("Hold the sensor still over the TRACK SURFACE (not the line)\r\n"
              "at its height on the car, then press the button.\r\n"));
    button_wait();

    sample_stats(1000, mn, mx, bg);

    print_ch_row_head();
    print_row(PSTR("  mean  "), bg);
    print_row(PSTR("  min   "), mn);
    print_row(PSTR("  max   "), mx);

    for (i = 0; i < NCH; i++)
    {
        check_ch(i, PSTR("steady over a still surface (noise < 30)"),
                 mx[i] - mn[i] < NOISE_MAX);
    }
}

/* 3. Sweep across the line: the reading farthest from the
 * background is the line value. */
static void test_line(void)
{
    uint16_t mn[NCH], mx[NCH], mean[NCH], contrast[NCH], lo[NCH], hi[NCH];
    uint8_t i, darker = 0, lighter = 0;

    print_header(PSTR("3. LINE CONTRAST"));
    print_P(PSTR("Press the button, then for 6 s sweep the sensor slowly\r\n"
              "back and forth across the line so EVERY channel passes\r\n"
              "over it. Keep the height constant.\r\n"));
    button_wait();
    print_P(PSTR("  go!\r\n"));

    sample_stats(6000, mn, mx, mean);

    /* Vote on the line polarity, only among channels that clearly
     * saw something; then use the majority on every channel, so
     * one glare spot cannot flip a channel the wrong way. */
    for (i = 0; i < NCH; i++)
    {
        lo[i] = bg[i] > mn[i] ? bg[i] - mn[i] : 0;
        hi[i] = mx[i] > bg[i] ? mx[i] - bg[i] : 0;

        if (hi[i] >= CONTRAST_MIN || lo[i] >= CONTRAST_MIN)
        {
            if (hi[i] > lo[i]) lighter++; else darker++;
        }
    }

    for (i = 0; i < NCH; i++)
    {
        line_v[i]   = (lighter > darker) ? mx[i] : mn[i];
        contrast[i] = (lighter > darker) ? hi[i] : lo[i];
    }

    print_ch_row_head();
    print_row(PSTR("  bg    "), bg);
    print_row(PSTR("  line  "), line_v);
    print_row(PSTR("  diff  "), contrast);

    for (i = 0; i < NCH; i++)
    {
        usable[i] = check_ch(i, PSTR("sees the line (contrast >= 100)"),
                             contrast[i] >= CONTRAST_MIN);
    }

    print_P(lighter > darker
            ? PSTR("  Line reads HIGHER than the background on most channels.\r\n")
            : PSTR("  Line reads LOWER than the background on most channels.\r\n"));

    check(PSTR("all channels that see the line agree which way it reads"),
          (lighter || darker) && (lighter == 0 || darker == 0));
}

/* 4. One pass IR1 -> IR5: each channel must see the line after
 * the one before it, or the wires are in the wrong order. */
static void test_order(void)
{
    uint32_t start, now;
    uint32_t t_peak[NCH] = { 0 };
    uint16_t best[NCH] = { 0 };
    uint16_t v[NCH], s;
    uint8_t i, in_order = 1, prev = 0xFF, seen = 0, missed = 0, compared = 0;

    print_header(PSTR("4. CHANNEL ORDER"));
    print_P(PSTR("Start with the line just outside the IR1 (outer left) end\r\n"
              "of the sensor. Press the button, then within 4 s move the\r\n"
              "sensor ONCE, slowly, so the line passes IR1 first and IR5\r\n"
              "last.\r\n"));
    button_wait();
    print_P(PSTR("  go!\r\n"));

    start = millis();

    while ((now = millis() - start) < 4000UL)
    {
        read_all(v);

        for (i = 0; i < NCH; i++)
        {
            s = strength(i, v[i]);

            if (s > best[i])
            {
                best[i] = s;
                t_peak[i] = now;
            }
        }
    }

    print_P(PSTR("  peak time (ms):"));

    for (i = 0; i < NCH; i++)
    {
        print_P(PSTR("  IR"));
        uart_putc((char)('1' + i));
        uart_putc('=');

        if (!usable[i] || best[i] < SEEN_STRENGTH)
        {
            print_P(PSTR("-"));

            if (usable[i])
            {
                missed++;
            }

            continue;
        }

        print_u32(t_peak[i]);
        seen++;

        /* Equal times also fail: a floating channel copies its
         * neighbour and peaks at the same moment. */
        if (prev != 0xFF)
        {
            compared++;

            if (t_peak[i] <= t_peak[prev])
            {
                in_order = 0;
            }
        }

        prev = i;
    }

    nl();

    check(PSTR("every usable channel saw the line pass"), seen && !missed);

    if (!check(PSTR("channels saw it in order IR1 -> IR5 (2 or more compared)"),
               in_order && compared >= 1))
    {
        print_P(PSTR("  -> two signal wires are swapped (A3 must be IR3, A2\r\n"
                  "     IR4), or the pass went the wrong way. Repeat once.\r\n"));
    }
}

/* 5. How long one full read takes. */
static void test_speed(void)
{
    uint16_t v[NCH];
    uint32_t t0, us;
    uint8_t k;

    print_header(PSTR("5. READ SPEED"));

    t0 = micros();

    for (k = 0; k < 100; k++)
    {
        read_all(v);
    }

    us = (micros() - t0) / 100UL;

    print_P(PSTR("  one 5-channel read: "));
    print_u32(us);
    print_P(PSTR(" us -> "));
    print_u32(us ? 1000000UL / us : 0);
    print_P(PSTR(" reads/s\r\n  at "));
    print_u32(TOP_SPEED_MMS);
    print_P(PSTR(" mm/s the car moves "));
    print_u32(TOP_SPEED_MMS * us / 1000UL);
    print_P(PSTR(" um per read\r\n"));

    check(PSTR("read under 2 ms (car moves < 4 mm per read)"), us < 2000);
}

/* 6. Live: bars + position. Runs forever. */
static void live_view(void)
{
    uint16_t v[NCH], s[NCH];
    int32_t pos;
    uint8_t i, j;

    print_header(PSTR("6. LIVE VIEW (reset to stop)"));
    print_P(PSTR("Bars: . = background, # = on the line. pos5 uses all 5\r\n"
              "channels, pos3 the centre 3 (IR2-IR4). -2000 = under IR1,\r\n"
              "0 = under IR3, +2000 = under IR5.\r\n"));
    delay_ms(1500);

    while (1)
    {
        read_all(v);

        for (i = 0; i < NCH; i++)
        {
            s[i] = strength(i, v[i]);

            uart_putc('|');

            for (j = 0; j < 5; j++)
            {
                uart_putc(s[i] > (uint16_t)(j * 200 + 100) ? '#' : '.');
            }
        }

        print_P(PSTR("|  pos5 "));

        if (position(s, 0, 4, &pos))
        {
            print_i32(pos);
        }
        else
        {
            print_P(PSTR("LOST"));
        }

        print_P(PSTR("  pos3 "));

        if (position(s, 1, 3, &pos))
        {
            print_i32(pos);
        }
        else
        {
            print_P(PSTR("LOST"));
        }

        print_P(PSTR("  raw"));

        for (i = 0; i < NCH; i++)
        {
            uart_putc(' ');
            print_u32(v[i]);
        }

        print_P(PSTR("        \r\n"));

        delay_ms(150);
    }
}


/* ============================================================
 * MAIN
 * ============================================================ */

int main(void)
{
    drivers_off();
    timer2_init();
    uart_init();
    button_init();
    adc_init();

    sei();

    print_header(PSTR("TACHYON LINE SENSOR TEST"));
    print_P(PSTR("Waveshare 12223, 5 channels. Press the button to start.\r\n"));
    button_wait();

    test_raw();
    test_background();
    test_line();
    test_order();
    test_speed();

    print_P(PSTR("\r\nRESULT: "));
    print_u32(tests_passed);
    print_P(PSTR(" passed, "));
    print_u32(tests_failed);
    print_P(PSTR(" failed\r\n"));

    live_view();

    return 0;
}
