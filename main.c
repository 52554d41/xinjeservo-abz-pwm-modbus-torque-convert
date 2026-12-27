#define F_CPU 16000000UL

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <stdbool.h>
#include <stdint.h>

#define ENCODER_PPR          360U
#define COUNTS_PER_REV       (ENCODER_PPR * 4U)

#define STEP_RATE_HZ         20000UL
#define TICKS_PER_MS         (STEP_RATE_HZ / 1000UL)

#define DEADBAND_DEG         0U
#define DEADBAND_COUNTS      (DEADBAND_DEG * 4U)

#define MOTOR_MAX_CMD        16383U
#define DIR_INVERT           0

#define PWM_MIN_PERIOD_TICKS 3200U
#define PWM_MAX_PERIOD_TICKS 16000U
#define PWM_TIMEOUT_MS       10U

#define MOTOR_CMD_HYST       16U
#define MOTOR_REFRESH_MS     100U

#define MODBUS_BAUD          9600UL
#define MODBUS_SLAVE_ID      0x01U
#define MODBUS_FUNC_READ     0x03U
#define MODBUS_FUNC_WRITE    0x06U
#define MODBUS_REG_ANGLE     0x1003U
#define MODBUS_REG_MOTOR     0x0321U
#define MODBUS_TIMEOUT_MS    50U
#define MODBUS_POLL_GAP_MS   5U

#define A_PIN                (1U << PD2)
#define B_PIN                (1U << PD3)
#define Z_PIN                (1U << PD4)
#define ABZ_MASK             (A_PIN | B_PIN | Z_PIN)

#define PWM_PIN              (1U << PB0)
#define DIR_PIN              (1U << PB1)

static const uint8_t quad_lut[4] = {
    0U,
    A_PIN,
    (A_PIN | B_PIN),
    B_PIN
};

static volatile uint16_t target_count     = 0;
static volatile uint16_t current_count    = 0;
static volatile uint16_t millis_counter   = 0;

static volatile uint16_t pwm_high_ticks   = 0;
static volatile uint16_t pwm_period_ticks = 0;
static volatile uint16_t pwm_last_edge_ms = 0;
static volatile bool     pwm_has_edges    = false;

static inline void write_abz(uint16_t count) {
    uint8_t out = quad_lut[count & 0x03U];
    if (count == 0U) {
        out |= Z_PIN;
    }
    PORTD = (PORTD & ~ABZ_MASK) | out;
}

static inline uint16_t angle_deg_to_count(uint16_t angle_deg) {
    if (angle_deg >= 360U) {
        angle_deg %= 360U;
    }
    return angle_deg << 2;
}

ISR(TIMER2_COMPA_vect) {
    static uint8_t ms_subtick = 0;
    if (++ms_subtick >= TICKS_PER_MS) {
        ms_subtick = 0;
        millis_counter++;
    }

    uint16_t tgt = target_count;
    uint16_t cur = current_count;

    if (tgt == cur) {
        return;
    }

    int16_t diff = (int16_t)tgt - (int16_t)cur;
    if (diff > (int16_t)(COUNTS_PER_REV / 2U)) {
        diff -= (int16_t)COUNTS_PER_REV;
    } else if (diff < -(int16_t)(COUNTS_PER_REV / 2U)) {
        diff += (int16_t)COUNTS_PER_REV;
    }

    if (diff > (int16_t)DEADBAND_COUNTS) {
        cur++;
        if (cur >= COUNTS_PER_REV) {
            cur = 0U;
        }
        current_count = cur;
        write_abz(cur);
    } else if (diff < -(int16_t)DEADBAND_COUNTS) {
        cur = (cur == 0U) ? (COUNTS_PER_REV - 1U) : (cur - 1U);
        current_count = cur;
        write_abz(cur);
    }
}

ISR(TIMER1_CAPT_vect) {
    static uint16_t last_rise = 0;
    static uint16_t last_high = 0;
    static bool     have_rise = false;
    static bool     have_fall = false;

    uint16_t captured = ICR1;

    if (TCCR1B & (1U << ICES1)) {
        if (have_rise) {
            uint16_t period = captured - last_rise;
            if (have_fall && period >= PWM_MIN_PERIOD_TICKS && period <= PWM_MAX_PERIOD_TICKS) {
                pwm_period_ticks = period;
                pwm_high_ticks   = (last_high > period) ? period : last_high;
                pwm_last_edge_ms = millis_counter;
                pwm_has_edges    = true;
            }
        }
        last_rise = captured;
        have_rise = true;
        have_fall = false;

        TCCR1B &= ~(1U << ICES1);
        TIFR1   = (1U << ICF1);

        if (!(PINB & PWM_PIN)) {
            last_high = 0U;
            have_fall = true;
            TCCR1B   |= (1U << ICES1);
            TIFR1     = (1U << ICF1);
        }
    } else {
        last_high = captured - last_rise;
        have_fall = true;

        TCCR1B |= (1U << ICES1);
        TIFR1   = (1U << ICF1);

        if (PINB & PWM_PIN) {
            uint16_t now    = TCNT1;
            uint16_t period = now - last_rise;
            if (period >= PWM_MIN_PERIOD_TICKS && period <= PWM_MAX_PERIOD_TICKS) {
                pwm_period_ticks = period;
                pwm_high_ticks   = period;
                pwm_last_edge_ms = millis_counter;
                pwm_has_edges    = true;
            }
            last_rise = now;
            have_rise = true;
            have_fall = false;
            TCCR1B   &= ~(1U << ICES1);
            TIFR1     = (1U << ICF1);
        }
    }
}

static uint16_t get_ms(void) {
    uint16_t ms;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ms = millis_counter;
    }
    return ms;
}

static void delay_ms(uint16_t ms) {
    uint16_t start = get_ms();
    while ((uint16_t)(get_ms() - start) < ms) {
    }
}

static void timer2_init(void) {
    TCCR2A = (1U << WGM21);
    TCCR2B = (1U << CS21);
    OCR2A  = (uint8_t)((F_CPU / (8UL * STEP_RATE_HZ)) - 1UL);
    TIMSK2 = (1U << OCIE2A);
}

static void timer1_pwm_capture_init(void) {
    DDRB  &= ~(PWM_PIN | DIR_PIN);
    PORTB &= ~PWM_PIN;

    TCCR1A = 0;
    TCCR1B = (1U << ICNC1) | (1U << ICES1) | (1U << CS10);
    TIFR1  = (1U << ICF1);
    TIMSK1 = (1U << ICIE1);
}

static void uart_init(void) {
    uint16_t ubrr = (uint16_t)(((F_CPU + (4UL * MODBUS_BAUD)) / (8UL * MODBUS_BAUD)) - 1UL);
    UCSR0A = (1U << U2X0);
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)(ubrr & 0xFFU);
    UCSR0C = (1U << UCSZ01) | (1U << UCSZ00);
    UCSR0B = (1U << RXEN0)  | (1U << TXEN0);
}

static void uart_send_byte(uint8_t data) {
    while (!(UCSR0A & (1U << UDRE0))) {
    }
    UDR0 = data;
}

static int16_t read_pwm_dir_command(void) {
    uint16_t high, period, last_ms;
    bool has_edges;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        high      = pwm_high_ticks;
        period    = pwm_period_ticks;
        last_ms   = pwm_last_edge_ms;
        has_edges = pwm_has_edges;
    }

    uint16_t mag = 0U;
    if (!has_edges || (uint16_t)(get_ms() - last_ms) >= PWM_TIMEOUT_MS) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            if (pwm_last_edge_ms == last_ms) {
                pwm_has_edges = false;
            }
        }
        mag = (PINB & PWM_PIN) ? MOTOR_MAX_CMD : 0U;
    } else if (period > 0U) {
        if (high > period) {
            high = period;
        }
        mag = (uint16_t)((((uint32_t)high * MOTOR_MAX_CMD) + (period / 2U)) / period);
    }

    bool reverse = ((PINB & DIR_PIN) == 0U);
#if DIR_INVERT
    reverse = !reverse;
#endif

    return reverse ? -(int16_t)mag : (int16_t)mag;
}

static uint16_t modbus_crc16(const uint8_t *buf, uint8_t len) {
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t bit = 0; bit < 8U; bit++) {
            if (crc & 0x0001U) {
                crc = (crc >> 1) ^ 0xA001U;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static bool modbus_rx_bytes(uint8_t *rx, uint8_t len) {
    uint8_t idx = 0;
    uint16_t start_ms = get_ms();

    while (idx < len) {
        if (UCSR0A & (1U << RXC0)) {
            uint8_t status = UCSR0A;
            uint8_t byte   = UDR0;
            if (status & ((1U << FE0) | (1U << DOR0) | (1U << UPE0))) {
                return false;
            }
            rx[idx++] = byte;
        } else if ((uint16_t)(get_ms() - start_ms) >= MODBUS_TIMEOUT_MS) {
            return false;
        }
    }
    return true;
}

static void modbus_tx_frame(const uint8_t *tx, uint8_t len) {
    while (UCSR0A & (1U << RXC0)) {
        (void)UDR0;
    }
    for (uint8_t i = 0; i < len; i++) {
        uart_send_byte(tx[i]);
    }
}

static bool modbus_read_angle_deg(uint16_t *out_deg) {
    uint8_t tx[8];
    tx[0] = MODBUS_SLAVE_ID;
    tx[1] = MODBUS_FUNC_READ;
    tx[2] = (uint8_t)(MODBUS_REG_ANGLE >> 8);
    tx[3] = (uint8_t)(MODBUS_REG_ANGLE & 0xFFU);
    tx[4] = 0x00U;
    tx[5] = 0x01U;

    uint16_t tx_crc = modbus_crc16(tx, 6U);
    tx[6] = (uint8_t)(tx_crc & 0xFFU);
    tx[7] = (uint8_t)(tx_crc >> 8);

    modbus_tx_frame(tx, sizeof(tx));

    uint8_t rx[7];
    if (!modbus_rx_bytes(rx, sizeof(rx))) {
        return false;
    }
    if (rx[0] != MODBUS_SLAVE_ID || rx[1] != MODBUS_FUNC_READ || rx[2] != 0x02U) {
        return false;
    }

    uint16_t calc_crc = modbus_crc16(rx, 5U);
    uint16_t recv_crc = (uint16_t)rx[5] | ((uint16_t)rx[6] << 8);
    if (calc_crc != recv_crc) {
        return false;
    }

    uint16_t value = ((uint16_t)rx[3] << 8) | rx[4];
    if (value > 0x0168U) {
        return false;
    }

    *out_deg = value;
    return true;
}

static bool modbus_write_motor_cmd(int16_t cmd) {
    uint16_t reg_val = (uint16_t)cmd;

    uint8_t tx[8];
    tx[0] = MODBUS_SLAVE_ID;
    tx[1] = MODBUS_FUNC_WRITE;
    tx[2] = (uint8_t)(MODBUS_REG_MOTOR >> 8);
    tx[3] = (uint8_t)(MODBUS_REG_MOTOR & 0xFFU);
    tx[4] = (uint8_t)(reg_val >> 8);
    tx[5] = (uint8_t)(reg_val & 0xFFU);

    uint16_t tx_crc = modbus_crc16(tx, 6U);
    tx[6] = (uint8_t)(tx_crc & 0xFFU);
    tx[7] = (uint8_t)(tx_crc >> 8);

    modbus_tx_frame(tx, sizeof(tx));

    uint8_t rx[8];
    if (!modbus_rx_bytes(rx, sizeof(rx))) {
        return false;
    }
    for (uint8_t i = 0; i < sizeof(tx); i++) {
        if (rx[i] != tx[i]) {
            return false;
        }
    }
    return true;
}

int main(void) {
    DDRD |= ABZ_MASK;
    uart_init();
    timer1_pwm_capture_init();
    timer2_init();
    sei();

    uint16_t angle_deg = 0;
    while (!modbus_read_angle_deg(&angle_deg)) {
        delay_ms(MODBUS_POLL_GAP_MS);
    }

    uint16_t initial_count = angle_deg_to_count(angle_deg);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        current_count = initial_count;
        target_count  = initial_count;
        write_abz(initial_count);
    }

    int16_t  last_motor_cmd   = 0;
    uint16_t last_motor_tx_ms = get_ms();
    bool     motor_synced     = false;

    while (1) {
        if (modbus_read_angle_deg(&angle_deg)) {
            uint16_t new_target = angle_deg_to_count(angle_deg);
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                target_count = new_target;
            }
        }
        delay_ms(MODBUS_POLL_GAP_MS);

        int16_t motor_cmd = read_pwm_dir_command();
        int32_t delta     = (int32_t)motor_cmd - (int32_t)last_motor_cmd;
        uint16_t abs_diff = (delta < 0) ? (uint16_t)(-delta) : (uint16_t)delta;

        bool need_write = !motor_synced
                       || (motor_cmd == 0 && last_motor_cmd != 0)
                       || (abs_diff >= MOTOR_CMD_HYST)
                       || ((uint16_t)(get_ms() - last_motor_tx_ms) >= MOTOR_REFRESH_MS);

        if (need_write) {
            if (modbus_write_motor_cmd(motor_cmd)) {
                last_motor_cmd   = motor_cmd;
                last_motor_tx_ms = get_ms();
                motor_synced     = true;
            }
            delay_ms(MODBUS_POLL_GAP_MS);
        }
    }
}

```
