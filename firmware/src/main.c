#define F_CPU 16000000UL

#include <avr/interrupt.h>
#include <avr/io.h>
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
#define ADC_CH_IR_RIGHT     2U
#define ADC_CH_IR_MID       3U
#define ADC_DIDR0_MASK      ((1U << ADC0D) | (1U << ADC1D) | (1U << ADC2D) | (1U << ADC3D))
#define ADC_REF_BITS        (1U << REFS0)
#define ADC_PRESCALER_BITS  ((1U << ADPS2) | (1U << ADPS1) | (1U << ADPS0))

#define TICK_OCR            249U
#define TICK_CS_BITS        (1U << CS22)
#define TICK_VECT           TIMER2_COMPA_vect

#define PWM_TOP             2000U
#define PWM_TCCRA_CFG       ((1U << COM1A1) | (1U << COM1B1) | (1U << WGM11))
#define PWM_TCCRB_CFG       ((1U << WGM13)  | (1U << CS10))

#define BTN_DEBOUNCE_MS     20U
#define DUTY_MIN            150U
#define DUTY_MAX            1000U
#define RUN_DUTY            1000U
#define LAUNCH_RAMP_MS      50U
#define WHEEL_CPR           338UL
#define TARGET_DIST_MM      1000UL
#define LIGHT_AMBIENT_MS    200U
#define LIGHT_SAMPLE_MS     2U
#define LIGHT_DELTA         112U
#define LIGHT_CONFIRM       2U
#define LIGHT_EMA_SHIFT     6U
#define LINE_BG             973U
#define LINE_DARK           100U
#define LINE_LOST_SUM       250U
#define CTRL_PERIOD_MS      5U
#define STEER_KP            250L
#define STEER_KD            600L
#define STEER_MAX           400L
#define STEER_SIGN          1L

static volatile uint32_t g_ms;
static volatile uint32_t enc_edges[2];
static uint8_t adc_last_ch = 0xFFU;

ISR(TICK_VECT) {
    static uint16_t half_sec;
    g_ms++;
    if (++half_sec >= 500U) { half_sec = 0; LED_PIN = (1U << LED_BIT); }
}

ISR(ENC1_VECT) { enc_edges[0]++; }
ISR(ENC2_VECT) { enc_edges[1]++; }

static uint32_t millis(void) {
    uint8_t sreg = SREG; cli(); uint32_t v = g_ms; SREG = sreg; return v;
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

static uint8_t button_down(void) { return (BTN_PIN & (1U << BTN_BIT)) == 0U; }

static void button_wait_state(uint8_t down) {
    uint32_t t = millis();
    while ((millis() - t) < BTN_DEBOUNCE_MS) if (button_down() != down) t = millis();
}

static void button_wait(void) { button_wait_state(1U); button_wait_state(0U); }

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

static void motors_init(void) {
    M1_EN_PORT  &= (uint8_t)~(1U << M1_EN_BIT);  M1_EN_DDR  |= (uint8_t)(1U << M1_EN_BIT);
    M2_EN_PORT  &= (uint8_t)~(1U << M2_EN_BIT);  M2_EN_DDR  |= (uint8_t)(1U << M2_EN_BIT);
    M1_FWD_PORT &= (uint8_t)~(1U << M1_FWD_BIT); M1_FWD_DDR |= (uint8_t)(1U << M1_FWD_BIT);
    M2_FWD_PORT &= (uint8_t)~(1U << M2_FWD_BIT); M2_FWD_DDR |= (uint8_t)(1U << M2_FWD_BIT);
    M1_REV_PORT &= (uint8_t)~(1U << M1_REV_BIT); M1_REV_DDR |= (uint8_t)(1U << M1_REV_BIT);
    M2_REV_PORT &= (uint8_t)~(1U << M2_REV_BIT); M2_REV_DDR |= (uint8_t)(1U << M2_REV_BIT);
    TCCR1A = TCCR1B = 0U;
    M1_FWD_OCR = M2_FWD_OCR = TCNT1 = 0U;
    ICR1   = PWM_TOP;
    TCCR1A = (uint8_t)PWM_TCCRA_CFG;
    TCCR1B = (uint8_t)PWM_TCCRB_CFG;
    /* Wait one PWM period so compare outputs settle before enabling drivers. */
    TIFR1  = (uint8_t)(1U << TOV1);
    while (!(TIFR1 & (1U << TOV1))) {}
}

static void motors_coast(void) {
    /* Pull EN LOW before zeroing PWM; 0% duty with EN HIGH actively brakes. */
    M1_EN_PORT &= (uint8_t)~(1U << M1_EN_BIT);
    M2_EN_PORT &= (uint8_t)~(1U << M2_EN_BIT);
    M1_FWD_OCR = M2_FWD_OCR = 0U;
}

static void motors_drive(int32_t d1, int32_t d2) {
    if (d1 < (int32_t)DUTY_MIN) d1 = DUTY_MIN; else if (d1 > (int32_t)DUTY_MAX) d1 = DUTY_MAX;
    if (d2 < (int32_t)DUTY_MIN) d2 = DUTY_MIN; else if (d2 > (int32_t)DUTY_MAX) d2 = DUTY_MAX;
    M1_REV_PORT &= (uint8_t)~(1U << M1_REV_BIT);
    M2_REV_PORT &= (uint8_t)~(1U << M2_REV_BIT);
    M1_FWD_OCR = (uint16_t)(d1 * 2L);
    M2_FWD_OCR = (uint16_t)(d2 * 2L);
    M1_EN_PORT |= (uint8_t)(1U << M1_EN_BIT);
    M2_EN_PORT |= (uint8_t)(1U << M2_EN_BIT);
}

static void adc_init(void) {
    DIDR0  = (uint8_t)ADC_DIDR0_MASK;
    ADMUX  = (uint8_t)ADC_REF_BITS;
    ADCSRA = (uint8_t)((1U << ADEN) | ADC_PRESCALER_BITS);
}

static uint16_t adc_read(uint8_t ch) {
    ch &= 0x07U;
    if (ch != adc_last_ch) {
        ADMUX = (uint8_t)(ADC_REF_BITS | ch);
        adc_last_ch = ch;
        ADCSRA |= (uint8_t)(1U << ADSC); while (ADCSRA & (1U << ADSC)) {}
    }
    ADCSRA |= (uint8_t)(1U << ADSC); while (ADCSRA & (1U << ADSC)) {}
    return ADC;
}

static uint16_t ir_strength(uint16_t raw) {
    if (raw >= LINE_BG)   return 0U;
    if (raw <= LINE_DARK) return 1000U;
    return (uint16_t)(((uint32_t)(LINE_BG - raw) * 1000UL) / (LINE_BG - LINE_DARK));
}

static uint8_t line_read(int16_t *pos) {
    uint16_t sl = ir_strength(adc_read(ADC_CH_IR_LEFT));
    uint16_t sm = ir_strength(adc_read(ADC_CH_IR_MID));
    uint16_t sr = ir_strength(adc_read(ADC_CH_IR_RIGHT));
    uint16_t sum = sl + sm + sr;
    if (sum < LINE_LOST_SUM) return 0U;
    *pos = (int16_t)((((int32_t)sr - (int32_t)sl) * 1000L) / (int32_t)sum);
    return 1U;
}

int main(void) {
    motors_init(); button_init(); adc_init(); encoders_init(); timer2_init(); sei();

    while (1) {
        motors_coast();
        button_wait();

        uint32_t sum = 0UL, t0 = millis(), last = t0;
        uint16_t count = 0U;
        uint8_t cancelled = 0U;
        while ((millis() - t0) < LIGHT_AMBIENT_MS) {
            if (button_down()) { cancelled = 1U; break; }
            uint32_t now = millis();
            if ((now - last) >= LIGHT_SAMPLE_MS) { last = now; sum += adc_read(ADC_CH_LIGHT); count++; }
        }
        if (cancelled) { button_wait_state(0U); continue; }

        uint32_t base_acc = ((count ? (sum / count) : adc_read(ADC_CH_LIGHT)) << LIGHT_EMA_SHIFT);
        uint8_t confirm = 0U;
        while (confirm < LIGHT_CONFIRM) {
            if (button_down()) { cancelled = 1U; break; }
            uint32_t now = millis();
            if ((now - last) < LIGHT_SAMPLE_MS) continue;
            last = now;
            uint16_t light = adc_read(ADC_CH_LIGHT), baseline = (uint16_t)(base_acc >> LIGHT_EMA_SHIFT);
            if (light > (uint16_t)(baseline + LIGHT_DELTA)) confirm++;
            else { confirm = 0U; base_acc = base_acc - (base_acc >> LIGHT_EMA_SHIFT) + light; }
        }
        if (cancelled) { button_wait_state(0U); continue; }

        uint8_t sreg = SREG; cli(); enc_edges[0] = enc_edges[1] = 0UL; SREG = sreg;
        int16_t pos = 0, prev_pos = 0;
        uint8_t prev_seen = 0U, aborted = 0U;
        t0 = last = millis();

        while (1) {
            if (button_down()) { aborted = 1U; break; }
            uint32_t now = millis();
            if ((now - last) < CTRL_PERIOD_MS) continue;
            last = now;

            uint32_t e0, e1;
            sreg = SREG; cli(); e0 = enc_edges[0]; e1 = enc_edges[1]; SREG = sreg;
            if ((((e0 + e1) >> 1) * 2042UL) / (WHEEL_CPR * 10UL) >= TARGET_DIST_MM) break;

            uint32_t elapsed = now - t0;
            uint16_t base = (elapsed < LAUNCH_RAMP_MS)
                ? (uint16_t)(DUTY_MIN + (((uint32_t)(RUN_DUTY - DUTY_MIN) * elapsed) / LAUNCH_RAMP_MS))
                : RUN_DUTY;

            uint8_t seen = line_read(&pos);
            int16_t d_err = (seen && prev_seen) ? (int16_t)(pos - prev_pos) : 0;
            int32_t steer = STEER_SIGN * ((STEER_KP * (int32_t)pos + STEER_KD * (int32_t)d_err) / 1000L);
            if (steer > STEER_MAX) steer = STEER_MAX; else if (steer < -STEER_MAX) steer = -STEER_MAX;

            int32_t d1 = (int32_t)base + steer, d2 = (int32_t)base - steer;
            if (d1 > (int32_t)DUTY_MAX)      { d2 -= (d1 - (int32_t)DUTY_MAX); d1 = DUTY_MAX; }
            else if (d2 > (int32_t)DUTY_MAX) { d1 -= (d2 - (int32_t)DUTY_MAX); d2 = DUTY_MAX; }

            motors_drive(d1, d2);
            prev_pos = pos;
            prev_seen = seen;
        }

        motors_coast();
        if (aborted) button_wait_state(0U);
    }
}
