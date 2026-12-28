/*
 * TACHYON - PCB BRING-UP TEST (ICSP + CP2102 UART + 1 Hz LED)
 *
 * Board: ATmega328P (TQFP-32), 16 MHz crystal, plain C (avr-libc only).
 * Build + flash via Arduino Uno as ISP:
 *   make check                (verify ICSP wiring & chip signature)
 *   make fuses                (new chip once: 16 MHz crystal, 2.7 V BOD)
 *   make flash T=test_pcb     (compile and flash via avrdude)
 * Serial monitor: 115200 8N1 on CP2102 port.
 *
 * Pins (docs/pinout.tex, firmware v3):
 *   PD0 / PD1 : UART RXD / TXD (CP2102)
 *   PD4       : Button to GND (internal pull-up)
 *   PD5, PD6  : M1 / M2 driver EN (held LOW)
 *   PD7       : 1 Hz blinking LED (minimum project requirement)
 *   PB1..PB4  : M1 / M2 driver PWM (held LOW)
 */

#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <stdint.h>

#ifndef UART_BAUD
#define UART_BAUD 115200UL
#endif

/* Double-speed async (U2X0 = 1): UBRR = round(F_CPU / (8 * BAUD)) - 1 */
#define UART_UBRR ((F_CPU + 4UL * UART_BAUD) / (8UL * UART_BAUD) - 1UL)

#define BTN_DEBOUNCE_MS 20U


/* ============================================================
 * TIMER2: 1 ms tick + 1 Hz LED on PD7 (minimum project req.)
 * ============================================================ */

static volatile uint8_t tick_1ms = 0;
static volatile uint8_t blink_tick = 0;

static void timer2_init(void)
{
    PORTD &= (uint8_t)~(1 << PD7);
    DDRD  |= (1 << PD7);

    /* CTC: 16 MHz / 64 / 250 = 1000 Hz */
    TCCR2A = (1 << WGM21);
    OCR2A  = 249;
    TCNT2  = 0;
    TIFR2  = (1 << OCF2A);
    TIMSK2 = (1 << OCIE2A);
    TCCR2B = (1 << CS22);
}

ISR(TIMER2_COMPA_vect)
{
    static uint16_t half_sec = 0;

    tick_1ms = 1;

    if (++half_sec >= 500U)
    {
        half_sec = 0;
        PIND = (1 << PD7);      /* hardware toggle, single-register write */
        blink_tick = 1;
    }
}


/* ============================================================
 * UART0: CP2102 serial TX + RX
 * ============================================================ */

static void uart_init(void)
{
    UCSR0A = (1 << U2X0);
    UBRR0H = (uint8_t)(UART_UBRR >> 8);
    UBRR0L = (uint8_t)(UART_UBRR & 0xFFU);
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

static void uart_putc(char c)
{
    while (!(UCSR0A & (1 << UDRE0)))
    {
    }
    UDR0 = (uint8_t)c;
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
        buf[i++] = (char)('0' + (v % 10U));
        v /= 10U;
    } while (v);

    while (i)
    {
        uart_putc(buf[--i]);
    }
}

static void print_hex8(uint8_t v)
{
    static const char hex[] PROGMEM = "0123456789ABCDEF";

    uart_putc((char)pgm_read_byte(&hex[v >> 4]));
    uart_putc((char)pgm_read_byte(&hex[v & 0x0FU]));
}


/* ============================================================
 * GPIO: motor driver safety + button on PD4
 * ============================================================ */

static void gpio_init(void)
{
    /* Drive LOW before setting DDR to avoid glitches on BTS7960 inputs. */
    PORTD &= (uint8_t)~((1 << PD5) | (1 << PD6));
    DDRD  |= (1 << PD5) | (1 << PD6);

    PORTB &= (uint8_t)~((1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4));
    DDRB  |= (1 << PB1) | (1 << PB2) | (1 << PB3) | (1 << PB4);

    /* D4 button to GND, internal pull-up */
    DDRD  &= (uint8_t)~(1 << PD4);
    PORTD |= (1 << PD4);
}

static uint8_t button_down(void)
{
    return (PIND & (1 << PD4)) == 0;
}

static void print_reset_cause(uint8_t mcusr)
{
    /* Check PORF before BORF: cold power-up often sets both flags. */
    if (mcusr & (1 << PORF))
    {
        print_P(PSTR("POR"));
    }
    else if (mcusr & (1 << EXTRF))
    {
        print_P(PSTR("EXT"));
    }
    else if (mcusr & (1 << BORF))
    {
        print_P(PSTR("BOR"));
    }
    else if (mcusr & (1 << WDRF))
    {
        print_P(PSTR("WDT"));
    }
    else
    {
        print_P(PSTR("NONE"));
    }
}


/* ============================================================
 * MAIN
 * ============================================================ */

int main(void)
{
    uint8_t mcusr = MCUSR;
    uint32_t seconds = 0;
    uint8_t half_phase = 0;
    uint8_t btn_state = 0;
    uint8_t btn_count = 0;

    MCUSR = 0;
    wdt_disable();

    gpio_init();
    uart_init();
    timer2_init();
    sei();

    btn_state = button_down();

    print_P(PSTR("\r\n==============================\r\n"
                 " TACHYON PCB TEST - OK\r\n"
                 "==============================\r\n"
                 "MCU: ATmega328P @ 16 MHz, UART "));
    print_u32(UART_BAUD);
    print_P(PSTR(" 8N1\r\nReset: "));
    print_reset_cause(mcusr);
    print_P(PSTR("\r\nLED: D7 (PD7) blinking at 1 Hz\r\n"
                 "Drivers: EN/PWM held LOW\r\n"
                 "Type to test CP2102 RX echo; press D4 button to test input.\r\n\r\n"));

    while (1)
    {
        if (UCSR0A & (1 << RXC0))
        {
            uint8_t err = UCSR0A & ((1 << FE0) | (1 << DOR0) | (1 << UPE0));
            uint8_t b = UDR0;

            print_P(PSTR("[RX] "));
            if (b >= 0x20U && b <= 0x7EU)
            {
                uart_putc('\'');
                uart_putc((char)b);
                print_P(PSTR("' "));
            }
            print_P(PSTR("(0x"));
            print_hex8(b);
            uart_putc(')');
            if (err)
            {
                print_P(PSTR(" [ERR]"));
            }
            print_P(PSTR("\r\n"));
        }

        if (tick_1ms)
        {
            uint8_t raw = button_down();

            tick_1ms = 0;

            if (raw != btn_state)
            {
                if (++btn_count >= BTN_DEBOUNCE_MS)
                {
                    btn_state = raw;
                    btn_count = 0;
                    print_P(btn_state ? PSTR("[BTN] PRESSED\r\n")
                                      : PSTR("[BTN] RELEASED\r\n"));
                }
            }
            else
            {
                btn_count = 0;
            }
        }

        if (blink_tick)
        {
            blink_tick = 0;
            half_phase ^= 1U;

            if (!half_phase)
            {
                seconds++;
                print_P(PSTR("[OK] t="));
                print_u32(seconds);
                print_P(PSTR("s LED=1Hz BTN="));
                print_P(btn_state ? PSTR("DOWN\r\n") : PSTR("UP\r\n"));
            }
        }
    }
}
