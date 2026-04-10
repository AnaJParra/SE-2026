/* ============================================================
 * Agitador de muestras de sangre — Hospital Pablo Tobón Uribe
 * Controlador: ESP32 CP2102 (30 pines)
 * Framework:   ESP-IDF  |  Toolchain: PlatformIO + VS Code
 * ============================================================ */

#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"
#include "driver/ledc.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_task_wdt.h"

// ── Entradas analógicas ──────────────────────────────────────
#define POT_CHANNEL     ADC_CHANNEL_6   // Potenciómetro de velocidad

// ── Botones de dirección ─────────────────────────────────────
#define BTN_DIR1        14              // Sentido 1
#define BTN_DIR2        13              // Sentido 2

// ── Puente H (MOSFET discreto) ───────────────────────────────
// Lado alto: IRF9630 P-channel  →  se activan con nivel ALTO
// Lado bajo: IRFZ44N N-channel  →  PWM invertido (1023=apagado)
#define PIN_HS_LEFT     27  // Q1 — P, lado alto izquierdo
#define PIN_LS_LEFT     26  // Q2 — N, lado bajo izquierdo  (PWM canal 1, sentido 2)
#define PIN_HS_RIGHT    25  // Q3 — P, lado alto derecho
#define PIN_LS_RIGHT    33  // Q4 — N, lado bajo derecho    (PWM canal 0, sentido 1)

// ── Indicadores LED ──────────────────────────────────────────
#define LED_GREEN       32  // Verde  → sentido 1 activo
#define LED_RED          2  // Rojo   → sentido 2 activo

// ── Display 7 segmentos (cátodo común, activo en bajo) ───────
#define SEG_A   19
#define SEG_B   18
#define SEG_C    5
#define SEG_D   17
#define SEG_E   16
#define SEG_F    4
#define SEG_G   15

#define COM_H   21  // Dígito centenas
#define COM_T   22  // Dígito decenas
#define COM_U   23  // Dígito unidades

// ── Configuración PWM (LEDC) ─────────────────────────────────
#define PWM_CHAN_Q4     LEDC_CHANNEL_0
#define PWM_CHAN_Q2     LEDC_CHANNEL_1
#define PWM_TIMER       LEDC_TIMER_0
#define PWM_MODE        LEDC_LOW_SPEED_MODE
#define PWM_FREQ_HZ     5000
#define PWM_RESOLUTION  LEDC_TIMER_10_BIT
#define PWM_MAX         1023            // Resolución 10 bits → 2^10 - 1

// ── Temporización (µs, divisor de reloj = 80 → 1 tick = 1 µs) ─
#define PERIOD_MULTIPLEX    8000ULL     //  8 ms  → refresco de displays
#define PERIOD_ADC_POLL   100000ULL     // 100 ms → lectura de potenciómetro
#define DEBOUNCE_TIME     200000ULL     // 200 ms → antirebote de botones
#define BRAKE_TIME        500000ULL     // 500 ms → pausa antes de invertir

// ── Identificadores de dirección ─────────────────────────────
#define DIR_FORWARD     0   // Q1(P alto izq) + Q4(N bajo der)
#define DIR_REVERSE     1   // Q3(P alto der) + Q2(N bajo izq)

// ============================================================
// Variables de flags (escritas en ISR, leídas en main loop)
// ============================================================
static volatile bool flag_btn1      = false;
static volatile bool flag_btn2      = false;
static volatile bool flag_adc_tick  = false;
static volatile bool flag_mux       = false;

// Timestamps para antirebote
static volatile uint64_t last_btn1  = 0;
static volatile uint64_t last_btn2  = 0;

// Índice del dígito actualmente activo en el multiplex
static volatile int  active_digit   = 0;

// ============================================================
// Tabla de segmentos para dígitos 0–9
// Cada elemento: {A, B, C, D, E, F, G}  (0=encendido, 1=apagado)
// ============================================================
static const uint8_t SEG_TABLE[10][7] = {
    {0,0,0,0,0,0,1},  // 0
    {1,0,0,1,1,1,1},  // 1
    {0,0,1,0,0,1,0},  // 2
    {0,0,0,0,1,1,0},  // 3
    {1,0,0,1,1,0,0},  // 4
    {0,1,0,0,1,0,0},  // 5
    {0,1,0,0,0,0,0},  // 6
    {0,0,0,1,1,1,1},  // 7
    {0,0,0,0,0,0,0},  // 8
    {0,0,0,0,1,0,0},  // 9
};

static const uint8_t SEG_PINS[7] = {
    SEG_A, SEG_B, SEG_C, SEG_D, SEG_E, SEG_F, SEG_G
};

// ============================================================
// ISR — Botones
// ============================================================
static void IRAM_ATTR isr_btn1(void *arg) {
    uint64_t now = 0;
    timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &now);
    if (now - last_btn1 >= DEBOUNCE_TIME) {
        flag_btn1 = true;
        last_btn1 = now;
    }
}

static void IRAM_ATTR isr_btn2(void *arg) {
    uint64_t now = 0;
    timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &now);
    if (now - last_btn2 >= DEBOUNCE_TIME) {
        flag_btn2 = true;
        last_btn2 = now;
    }
}

// ============================================================
// ISR — Timers
// ============================================================
static bool IRAM_ATTR on_adc_tick(void *arg)  { flag_adc_tick = true; return true; }
static bool IRAM_ATTR on_mux_tick(void *arg)  { flag_mux      = true; return true; }

// ============================================================
// Apagar motor (estado seguro)
// Q1/Q3 P-channel → nivel bajo = apagado
// Q2/Q4 N-channel → duty = PWM_MAX = apagado
// ============================================================
static void motor_stop(void) {
    gpio_set_level(PIN_HS_LEFT,  0);
    gpio_set_level(PIN_HS_RIGHT, 0);
    ledc_set_duty(PWM_MODE, PWM_CHAN_Q4, PWM_MAX);
    ledc_update_duty(PWM_MODE, PWM_CHAN_Q4);
    ledc_set_duty(PWM_MODE, PWM_CHAN_Q2, PWM_MAX);
    ledc_update_duty(PWM_MODE, PWM_CHAN_Q2);
}

// ============================================================
// Activar sentido con el duty calculado
// ============================================================
static void motor_set_direction(int dir, int duty_inv) {
    if (dir == DIR_FORWARD) {
        // Sentido 1: Q1 encendido + Q4 PWM
        gpio_set_level(PIN_HS_RIGHT, 0);                        // Q3 apagado primero
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q2, PWM_MAX);          // Q2 apagado
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q2);
        gpio_set_level(PIN_HS_LEFT, 1);                         // Q1 encendido
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q4, duty_inv);         // Q4 PWM
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q4);
        gpio_set_level(LED_GREEN, 1);
        gpio_set_level(LED_RED,   0);
    } else {
        // Sentido 2: Q3 encendido + Q2 PWM
        gpio_set_level(PIN_HS_LEFT, 0);                         // Q1 apagado primero
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q4, PWM_MAX);          // Q4 apagado
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q4);
        gpio_set_level(PIN_HS_RIGHT, 1);                        // Q3 encendido
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q2, duty_inv);         // Q2 PWM
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q2);
        gpio_set_level(LED_GREEN, 0);
        gpio_set_level(LED_RED,   1);
    }
}

// ============================================================
// Actualizar duty PWM sin cambiar dirección
// ============================================================
static void motor_update_speed(int dir, int duty_inv) {
    if (dir == DIR_FORWARD) {
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q4, duty_inv);
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q4);
    } else {
        ledc_set_duty(PWM_MODE, PWM_CHAN_Q2, duty_inv);
        ledc_update_duty(PWM_MODE, PWM_CHAN_Q2);
    }
}

// ============================================================
// Escribir un dígito en el 7-segmentos usando la tabla
// ============================================================
static void display_write_digit(int n) {
    if (n < 0 || n > 9) return;
    for (int i = 0; i < 7; i++) {
        gpio_set_level(SEG_PINS[i], SEG_TABLE[n][i]);
    }
}

// ============================================================
// Apagar todos los segmentos y comunes
// ============================================================
static void display_blank(void) {
    for (int i = 0; i < 7; i++) gpio_set_level(SEG_PINS[i], 1);
    gpio_set_level(COM_H, 1);
    gpio_set_level(COM_T, 1);
    gpio_set_level(COM_U, 1);
}

// ============================================================
// Configurar un GPIO de salida e inicializarlo
// ============================================================
static void gpio_out_init(int pin, int initial_level) {
    gpio_config_t cfg = {
        .pin_bit_mask   = (1ULL << pin),
        .mode           = GPIO_MODE_OUTPUT,
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE
    };
    gpio_config(&cfg);
    gpio_set_level(pin, initial_level);
}

// ============================================================
// Configurar un GPIO de entrada con interrupción en flanco
// ============================================================
static void gpio_in_init(int pin) {
    gpio_config_t cfg = {
        .pin_bit_mask   = (1ULL << pin),
        .mode           = GPIO_MODE_INPUT,
        .pull_up_en     = GPIO_PULLUP_ENABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_NEGEDGE
    };
    gpio_config(&cfg);
}

// ============================================================
// Inicializar un timer periódico con ISR
// ============================================================
static void timer_periodic_init(timer_group_t grp, timer_idx_t idx,
                                 uint64_t period_us,
                                 timer_isr_t isr_fn) {
    timer_config_t cfg = {
        .divider     = 80,           // 80 MHz / 80 = 1 µs por tick
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_EN,
        .auto_reload = true
    };
    timer_init(grp, idx, &cfg);
    timer_set_alarm_value(grp, idx, period_us);
    timer_isr_callback_add(grp, idx, isr_fn, NULL, 0);
    timer_enable_intr(grp, idx);
    timer_start(grp, idx);
}

// ============================================================
// Inicializar timer libre (sin alarma) para antirebote
// ============================================================
static void timer_freerun_init(timer_group_t grp, timer_idx_t idx) {
    timer_config_t cfg = {
        .divider     = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en  = TIMER_PAUSE,
        .alarm_en    = TIMER_ALARM_DIS,
        .auto_reload = false
    };
    timer_init(grp, idx, &cfg);
    timer_set_counter_value(grp, idx, 0);
    timer_start(grp, idx);
}

// ============================================================
// app_main
// ============================================================
void app_main(void) {

    // ── Watchdog ─────────────────────────────────────────────
    const esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms    = 5000,
        .idle_core_mask = 0,
        .trigger_panic  = true
    };
    esp_task_wdt_init(&wdt_cfg);
    esp_task_wdt_add(NULL);

    // ── GPIOs de salida ───────────────────────────────────────
    // Segmentos (1 = apagado en cátodo común)
    for (int i = 0; i < 7; i++) gpio_out_init(SEG_PINS[i], 1);

    // Comunes (1 = dígito apagado)
    gpio_out_init(COM_H, 1);
    gpio_out_init(COM_T, 1);
    gpio_out_init(COM_U, 1);

    // LEDs indicadores
    gpio_out_init(LED_GREEN, 0);
    gpio_out_init(LED_RED,   0);

    // Pines P-channel del puente H (0 = apagado)
    gpio_out_init(PIN_HS_LEFT,  0);
    gpio_out_init(PIN_HS_RIGHT, 0);

    // ── GPIOs de entrada ──────────────────────────────────────
    gpio_in_init(BTN_DIR1);
    gpio_in_init(BTN_DIR2);

    // ── PWM (LEDC) ────────────────────────────────────────────
    // duty = PWM_MAX al inicio → N-channel apagado → motor parado
    ledc_timer_config_t ledc_tmr = {
        .speed_mode      = PWM_MODE,
        .timer_num       = PWM_TIMER,
        .duty_resolution = PWM_RESOLUTION,
        .freq_hz         = PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_tmr);

    ledc_channel_config_t ch_q4 = {
        .speed_mode = PWM_MODE, .channel  = PWM_CHAN_Q4,
        .timer_sel  = PWM_TIMER,.gpio_num  = PIN_LS_RIGHT,
        .intr_type  = LEDC_INTR_DISABLE, .duty = PWM_MAX, .hpoint = 0
    };
    ledc_channel_config(&ch_q4);

    ledc_channel_config_t ch_q2 = {
        .speed_mode = PWM_MODE, .channel  = PWM_CHAN_Q2,
        .timer_sel  = PWM_TIMER,.gpio_num  = PIN_LS_LEFT,
        .intr_type  = LEDC_INTR_DISABLE, .duty = PWM_MAX, .hpoint = 0
    };
    ledc_channel_config(&ch_q2);

    // ── ADC ───────────────────────────────────────────────────
    adc_oneshot_unit_handle_t adc_handle;
    adc_oneshot_unit_init_cfg_t adc_unit_cfg = { .unit_id = ADC_UNIT_1 };
    adc_oneshot_new_unit(&adc_unit_cfg, &adc_handle);

    adc_oneshot_chan_cfg_t adc_chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_DB_12
    };
    adc_oneshot_config_channel(adc_handle, POT_CHANNEL, &adc_chan_cfg);

    adc_cali_handle_t adc_cali;
    adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    adc_cali_create_scheme_line_fitting(&cali_cfg, &adc_cali);

    // ── Timers ────────────────────────────────────────────────
    timer_periodic_init(TIMER_GROUP_0, TIMER_0, PERIOD_ADC_POLL, on_adc_tick);  // 100 ms lectura ADC
    timer_freerun_init (TIMER_GROUP_0, TIMER_1);                                 // libre para antirebote
    timer_periodic_init(TIMER_GROUP_1, TIMER_0, PERIOD_MULTIPLEX, on_mux_tick); //   8 ms multiplex

    // ── ISR de botones ────────────────────────────────────────
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BTN_DIR1, isr_btn1, NULL);
    gpio_isr_handler_add(BTN_DIR2, isr_btn2, NULL);

    // ── Variables de estado ───────────────────────────────────
    int  current_dir   = DIR_FORWARD;   // Dirección activa
    int  pending_dir   = DIR_FORWARD;   // Dirección solicitada durante freno
    bool braking       = false;         // Período de frenado activo
    uint64_t brake_start = 0;           // Timestamp inicio de freno

    int  speed_pct     = 0;             // Porcentaje de velocidad (0–100)
    int  duty_raw      = 0;             // duty_raw = speed_pct * PWM_MAX / 100
    int  duty_inv      = PWM_MAX;       // duty_inv = PWM_MAX - duty_raw (lógica invertida N-ch)

    int  adc_raw       = 0;
    int  voltage_mv    = 0;

    int  digit_h       = 0;             // Centenas del porcentaje
    int  digit_t       = 0;             // Decenas
    int  digit_u       = 0;             // Unidades

    // ── Estado inicial: sentido 1 listo, velocidad 0, LED verde ─
    gpio_set_level(LED_GREEN,    1);
    gpio_set_level(LED_RED,      0);
    gpio_set_level(PIN_HS_LEFT,  1);    // Q1 encendido (listo para girar)
    gpio_set_level(PIN_HS_RIGHT, 0);    // Q3 apagado

    // ─────────────────────────────────────────────────────────
    // Loop principal
    // ─────────────────────────────────────────────────────────
    while (1) {
        esp_task_wdt_reset();

        // ── Multiplexación de displays (cada 8 ms) ────────────
        if (flag_mux) {
            flag_mux = false;
            display_blank();  // apagar todo antes de cambiar dígito

            if (active_digit == 0) {
                display_write_digit(digit_h);
                gpio_set_level(COM_H, 0);
                active_digit = 1;
            } else if (active_digit == 1) {
                display_write_digit(digit_t);
                gpio_set_level(COM_T, 0);
                active_digit = 2;
            } else {
                display_write_digit(digit_u);
                gpio_set_level(COM_U, 0);
                active_digit = 0;
            }
        }

        // ── Botón sentido 1 ───────────────────────────────────
        if (flag_btn1) {
            flag_btn1 = false;
            if (current_dir != DIR_FORWARD && !braking) {
                braking     = true;
                pending_dir = DIR_FORWARD;
                motor_stop();
                timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &brake_start);
            }
        }

        // ── Botón sentido 2 ───────────────────────────────────
        if (flag_btn2) {
            flag_btn2 = false;
            if (current_dir != DIR_REVERSE && !braking) {
                braking     = true;
                pending_dir = DIR_REVERSE;
                motor_stop();
                timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &brake_start);
            }
        }

        // ── Período de freno (500 ms) ─────────────────────────
        if (braking) {
            uint64_t now = 0;
            timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &now);
            if (now - brake_start >= BRAKE_TIME) {
                braking     = false;
                current_dir = pending_dir;
                motor_set_direction(current_dir, duty_inv);
            }
        }

        // ── Lectura ADC y actualización de velocidad (100 ms) ─
        if (flag_adc_tick) {
            flag_adc_tick = false;

            adc_oneshot_read(adc_handle, POT_CHANNEL, &adc_raw);
            adc_cali_raw_to_voltage(adc_cali, adc_raw, &voltage_mv);

            speed_pct = voltage_mv * 100 / 3300;
            if (speed_pct > 100) speed_pct = 100;
            if (speed_pct <   0) speed_pct = 0;

            duty_raw = speed_pct * PWM_MAX / 100;
            duty_inv = PWM_MAX - duty_raw;
            // duty_inv = PWM_MAX  → N-channel OFF (0 % velocidad)
            // duty_inv = 0        → N-channel ON  (100 % velocidad)

            if (!braking) {
                motor_update_speed(current_dir, duty_inv);
            }

            // Descomponer porcentaje en dígitos para el display
            digit_h = speed_pct / 100;
            digit_t = (speed_pct % 100) / 10;
            digit_u = speed_pct % 10;
        }
    }
}