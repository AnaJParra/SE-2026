// Juego: PONG
// Dos paletas (roja izquierda, verde derecha) y una pelota (alterna entre rojo/verde)
// La paleta roja se controla con el botón (se mueve hacia abajo)
// La paleta verde es automática (sigue a la pelota)
// El botón mueve la paleta roja 1 fila hacia abajo (con wrap-around)
//
// Matriz de ÁNODO COMÚN por filas, CÁTODO COMÚN por columnas
// Sin transistores → cátodo directo al GPIO
//   Fila activa   → GPIO=1 (ánodo en HIGH)
//   LED encendido → GPIO=0 (cátodo en LOW,  lógica negada)
//   LED apagado   → GPIO=1 (cátodo en HIGH, lógica negada)

#include <stdio.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"
#include "esp_task_wdt.h"

/* ================================================================
    PINES DE LAS 8 FILAS (ÁNODOS)
    PIN de la matriz → GPIO del ESP32
    GPIO=1 → fila activa
    GPIO=0 → fila inactiva*/

#define ROW1 13  // PIN22 → Fila 1 (arriba)
#define ROW2 12  // PIN19 → Fila 2
#define ROW3 14  // PIN16 → Fila 3
#define ROW4 27  // PIN13 → Fila 4
#define ROW5 26  // PIN3  → Fila 5
#define ROW6 25  // PIN6  → Fila 6
#define ROW7 33  // PIN9  → Fila 7
#define ROW8 32  // PIN12 → Fila 8 (abajo)

/* ================================================================
    PINES DE LAS 8 COLUMNAS ROJAS (CÁTODOS directos)
    GPIO=0 → cátodo a GND → LED ROJO ENCIENDE (lógica negada)
    GPIO=1 → cátodo a HIGH → LED ROJO APAGADO*/

#define COL_R1 23  // PIN24 → Col 1 roja
#define COL_R2 22  // PIN21 → Col 2 roja
#define COL_R3 21  // PIN18 → Col 3 roja
#define COL_R4 3   // PIN15 → Col 4 roja
#define COL_R5 1   // PIN1  → Col 5 roja
#define COL_R6 36  // PIN4  → Col 6 roja
#define COL_R7 35  // PIN7  → Col 7 roja
#define COL_R8 34  // PIN10 → Col 8 roja

/* ================================================================
    PINES DE LAS 8 COLUMNAS VERDES (CÁTODOS directos)
    GPIO=0 → LED VERDE ENCIENDE (lógica negada)
    GPIO=1 → LED VERDE APAGADO*/

#define COL_G1 19  // PIN23 → Col 1 verde
#define COL_G2 18  // PIN20 → Col 2 verde
#define COL_G3 5   // PIN17 → Col 3 verde
#define COL_G4 17  // PIN14 → Col 4 verde
#define COL_G5 16  // PIN2  → Col 5 verde
#define COL_G6 4   // PIN5  → Col 6 verde
#define COL_G7 2   // PIN8  → Col 7 verde
#define COL_G8 15  // PIN11 → Col 8 verde

/* ================================================================
    BOTÓN
    GPIO39 → pull-up interno habilitado
    No presionado → HIGH, Presionado → LOW*/

#define BTN 39

/* ================================================================
    TIEMPOS */

#define DOS_MS      2000ULL   // 2ms por fila → ciclo 16ms = 62Hz

#define TICK_PELOTA  400000ULL // 400ms → velocidad de la pelota

#define TICK_PALETA  300000ULL // 300ms → velocidad de respuesta del botón
                                
#define DEBOUNCE_US  200000ULL // 200ms antirebote

#define TICKS_ANIMACION 6      // 6 ticks x 200ms = 1.2 segundos de animación
                                // Tiempo que dura el parpadeo de punto o game over

/* ================================================================
    VALORES DEL BUFFER DE PANTALLA */

#define APAGADO 0
#define ROJO    1  // Paleta izquierda (roja)
#define VERDE   2  // Paleta derecha (verde)
#define PELOTA  3  // Pelota (alterna entre colores según quién anotó)

/* ================================================================
    ESTADOS DEL JUEGO */

#define ESTADO_JUGANDO  0  // Juego activo: pelota se mueve
#define ESTADO_PUNTO    1  // Alguien anotó → parpadeo del color del ganador
#define ESTADO_GAMEOVER 2  // Game over cuando alguien llega a 5 puntos

/* ================================================================
    BUFFER DE PANTALLA
    screen[fila][columna] → 0=apagado, 1=rojo, 2=verde, 3=pelota
    El juego escribe aquí cada tick
    La multiplexación lee aquí cada 2ms y lo muestra en la matriz */

static uint8_t screen[8][8] = {0};

/* ================================================================
    VARIABLES VOLÁTILES */

static volatile bool bandera_boton     = false; // Botón presionado
static volatile bool bandera_tick      = false; // Timer → actualizar juego
static volatile bool bandera_multiplex = false; // Timer → cambiar fila
static volatile uint64_t ultimo_btn    = 0;     // Antirebote

static volatile int fila_actual = 0;
// Fila que muestra la multiplexación ahora mismo (0 a 7)


/* ================================================================
    ISR DEL BOTÓN */

static void IRAM_ATTR isr_boton(void *arg) {
    uint64_t ahora = 0;
    timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &ahora);
    if (ahora - ultimo_btn >= DEBOUNCE_US) {
        bandera_boton = true;
        ultimo_btn = ahora;
    }
}

// ================================================================
// ISR DEL TIMER 0 (TICK DEL JUEGO cada 200ms)
// Controla la velocidad de la pelota
// ================================================================
static bool IRAM_ATTR timer_isr_juego(void *arg) {
    bandera_tick = true;
    return true;
}

// ================================================================
// ISR DEL TIMER_GROUP_1/TIMER_0 (MULTIPLEXACIÓN cada 2ms)
// ================================================================
static bool IRAM_ATTR timer_isr_multiplex(void *arg) {
    bandera_multiplex = true;
    return true;
}

void app_main(void) {

    // ================================================================
    // WATCHDOG TIMER
    // ================================================================
    const esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = 5000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdt_cfg);
    esp_task_wdt_add(NULL);

    // ================================================================
    // CONFIGURAR LAS 8 FILAS como salidas → inicio en LOW
    // ================================================================
    gpio_config_t cfg_row1 = { 
        .pin_bit_mask = (1ULL << ROW1), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row1); 
    gpio_set_level(ROW1, 0);

    gpio_config_t cfg_row2 = { 
        .pin_bit_mask = (1ULL << ROW2), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row2); 
    gpio_set_level(ROW2, 0);

    gpio_config_t cfg_row3 = { 
        .pin_bit_mask = (1ULL << ROW3), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row3); 
    gpio_set_level(ROW3, 0);

    gpio_config_t cfg_row4 = { 
        .pin_bit_mask = (1ULL << ROW4), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row4); 
    gpio_set_level(ROW4, 0);

    gpio_config_t cfg_row5 = { 
        .pin_bit_mask = (1ULL << ROW5), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row5);
    gpio_set_level(ROW5, 0);

    gpio_config_t cfg_row6 = { 
        .pin_bit_mask = (1ULL << ROW6), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&cfg_row6); 
    gpio_set_level(ROW6, 0);

    gpio_config_t cfg_row7 = { 
        .pin_bit_mask = (1ULL << ROW7), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row7); 
    gpio_set_level(ROW7, 0);

    gpio_config_t cfg_row8 = { 
        .pin_bit_mask = (1ULL << ROW8), 
        .mode = GPIO_MODE_OUTPUT, 
        .pull_up_en = GPIO_PULLUP_DISABLE, 
        .pull_down_en = GPIO_PULLDOWN_DISABLE, 
        .intr_type = GPIO_INTR_DISABLE 
    };
    gpio_config(&cfg_row8); 
    gpio_set_level(ROW8, 0);

    // ================================================================
    // CONFIGURAR COLUMNAS ROJAS como salidas → inicio en HIGH (apagadas)
    // HIGH = apagado porque es lógica negada (cátodo directo)
    gpio_config_t cfg_cr1 = { .pin_bit_mask = (1ULL << COL_R1), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr1); gpio_set_level(COL_R1, 1);

    gpio_config_t cfg_cr2 = { .pin_bit_mask = (1ULL << COL_R2), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr2); gpio_set_level(COL_R2, 1);

    gpio_config_t cfg_cr3 = { .pin_bit_mask = (1ULL << COL_R3), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr3); gpio_set_level(COL_R3, 1);

    gpio_config_t cfg_cr4 = { .pin_bit_mask = (1ULL << COL_R4), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr4); gpio_set_level(COL_R4, 1);

    gpio_config_t cfg_cr5 = { .pin_bit_mask = (1ULL << COL_R5), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr5); gpio_set_level(COL_R5, 1);

    gpio_config_t cfg_cr6 = { .pin_bit_mask = (1ULL << COL_R6), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr6); gpio_set_level(COL_R6, 1);

    gpio_config_t cfg_cr7 = { .pin_bit_mask = (1ULL << COL_R7), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr7); gpio_set_level(COL_R7, 1);

    gpio_config_t cfg_cr8 = { .pin_bit_mask = (1ULL << COL_R8), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cr8); gpio_set_level(COL_R8, 1);


    // CONFIGURAR COLUMNAS VERDES como salidas → inicio en HIGH (apagadas)

    gpio_config_t cfg_cg1 = { .pin_bit_mask = (1ULL << COL_G1), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg1); gpio_set_level(COL_G1, 1);

    gpio_config_t cfg_cg2 = { .pin_bit_mask = (1ULL << COL_G2), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg2); gpio_set_level(COL_G2, 1);

    gpio_config_t cfg_cg3 = { .pin_bit_mask = (1ULL << COL_G3), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg3); gpio_set_level(COL_G3, 1);

    gpio_config_t cfg_cg4 = { .pin_bit_mask = (1ULL << COL_G4), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg4); gpio_set_level(COL_G4, 1);

    gpio_config_t cfg_cg5 = { .pin_bit_mask = (1ULL << COL_G5), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg5); gpio_set_level(COL_G5, 1);

    gpio_config_t cfg_cg6 = { .pin_bit_mask = (1ULL << COL_G6), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg6); gpio_set_level(COL_G6, 1);

    gpio_config_t cfg_cg7 = { .pin_bit_mask = (1ULL << COL_G7), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg7); gpio_set_level(COL_G7, 1);

    gpio_config_t cfg_cg8 = { .pin_bit_mask = (1ULL << COL_G8), .mode = GPIO_MODE_OUTPUT, .pull_up_en = GPIO_PULLUP_DISABLE, .pull_down_en = GPIO_PULLDOWN_DISABLE, .intr_type = GPIO_INTR_DISABLE };
    gpio_config(&cfg_cg8); gpio_set_level(COL_G8, 1);

    // ================================================================
    // CONFIGURAR BOTÓN con pull-up interno
    // ================================================================
    gpio_config_t cfg_btn = {
        .pin_bit_mask = (1ULL << BTN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,     // ✅ pull-up interno
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE         // Flanco de bajada = presionado
    };
    gpio_config(&cfg_btn);

    // ================================================================
    // CONFIGURAR TIMER 0 → TICK DEL JUEGO cada 200ms
    // Controla la velocidad de la pelota
    // ================================================================
    timer_config_t timer_cfg_juego = {
        .divider = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_EN,
        .auto_reload = true  // Se reinicia solo cada 200ms ✅
    };
    timer_init(TIMER_GROUP_0, TIMER_0, &timer_cfg_juego);
    timer_set_alarm_value(TIMER_GROUP_0, TIMER_0, TICK_PELOTA);
    timer_isr_callback_add(TIMER_GROUP_0, TIMER_0, timer_isr_juego, NULL, 0);
    timer_enable_intr(TIMER_GROUP_0, TIMER_0);
    timer_start(TIMER_GROUP_0, TIMER_0);

    // ================================================================
    // CONFIGURAR TIMER 1 → ANTIREBOTE + ALEATORIEDAD
    // Nunca se reinicia → antirebote correcto
    // Su valor en microsegundos es impredecible → genera dirección aleatoria
    // ================================================================
    timer_config_t timer_cfg_antirebote = {
        .divider = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_DIS,
        .auto_reload = false  // NUNCA se reinicia ✅
    };
    timer_init(TIMER_GROUP_0, TIMER_1, &timer_cfg_antirebote);
    timer_set_counter_value(TIMER_GROUP_0, TIMER_1, 0);
    timer_start(TIMER_GROUP_0, TIMER_1);

    // ================================================================
    // CONFIGURAR TIMER_GROUP_1/TIMER_0 → MULTIPLEXACIÓN cada 2ms
    //   GROUP_0 TIMER_0 → tick juego (200ms)
    //   GROUP_0 TIMER_1 → antirebote + aleatoriedad
    //   GROUP_1 TIMER_0 → multiplexación (2ms) ✅
    // ================================================================
    timer_config_t timer_cfg_multiplex = {
        .divider = 80,
        .counter_dir = TIMER_COUNT_UP,
        .counter_en = TIMER_PAUSE,
        .alarm_en = TIMER_ALARM_EN,
        .auto_reload = true  // Se reinicia solo cada 2ms ✅
    };
    timer_init(TIMER_GROUP_1, TIMER_0, &timer_cfg_multiplex);
    timer_set_alarm_value(TIMER_GROUP_1, TIMER_0, DOS_MS);
    timer_isr_callback_add(TIMER_GROUP_1, TIMER_0, timer_isr_multiplex, NULL, 0);
    timer_enable_intr(TIMER_GROUP_1, TIMER_0);
    timer_start(TIMER_GROUP_1, TIMER_0);

    // ================================================================
    // INSTALAR INTERRUPCIÓN DEL BOTÓN
    // ================================================================
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BTN, isr_boton, NULL);

    // ================================================================
    // VARIABLES DEL JUEGO PONG
    // ================================================================
    int paleta_roja_fila   = 3;  // Fila de la paleta roja (izquierda, columna 0)
    int paleta_verde_fila  = 3;  // Fila de la paleta verde (derecha, columna 7)
    
    int pelota_fila = 3;         // Fila de la pelota
    int pelota_col  = 3;         // Columna de la pelota (empieza en el centro)
    int dir_fila = 1;            // Dirección vertical: 1 = abajo, -1 = arriba
    int dir_col  = 1;            // Dirección horizontal: 1 = derecha, -1 = izquierda
    
    int puntos_rojo  = 0;        // Puntos del jugador rojo (izquierda)
    int puntos_verde = 0;        // Puntos del jugador verde (derecha)
    
    int estado = ESTADO_JUGANDO; // Estado actual del juego
    uint8_t color_punto = ROJO;  // Color del punto en animación (rojo si anotó rojo)
    
    int  ticks_animacion  = 0;    // Cuenta ticks de la animación
    bool estado_parpadeo  = false; // Estado del parpadeo en la animación
    
    uint64_t valor_timer = 0; // Para leer TIMER_1 y generar dirección aleatoria
    
    // Generar dirección inicial aleatoria
    timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &valor_timer);
    if (valor_timer % 2 == 0) {
        dir_fila = 1;
    } else {
        dir_fila = -1;
    }
    if ((valor_timer / 2) % 2 == 0) {
        dir_col = 1;
    } else {
        dir_col = -1;
    }

    // ================================================================
    // LOOP PRINCIPAL
    // ================================================================
    while (1) {

        esp_task_wdt_reset();

        // ============================================================
        // MULTIPLEXACIÓN DE LA MATRIZ (cada 2ms)
        // ============================================================
        // Lógica negada para cátodos directos:
        //   LED encendido → cátodo en LOW  (GPIO=0)
        //   LED apagado   → cátodo en HIGH (GPIO=1)
        // ============================================================
        if (bandera_multiplex) {
            bandera_multiplex = false;

            // Paso 1: Apagar todas las filas
            gpio_set_level(ROW1, 0); gpio_set_level(ROW2, 0);
            gpio_set_level(ROW3, 0); gpio_set_level(ROW4, 0);
            gpio_set_level(ROW5, 0); gpio_set_level(ROW6, 0);
            gpio_set_level(ROW7, 0); gpio_set_level(ROW8, 0);

            // Paso 2: Poner TODAS las columnas en HIGH (apagadas)
            gpio_set_level(COL_R1, 1); gpio_set_level(COL_R2, 1);
            gpio_set_level(COL_R3, 1); gpio_set_level(COL_R4, 1);
            gpio_set_level(COL_R5, 1); gpio_set_level(COL_R6, 1);
            gpio_set_level(COL_R7, 1); gpio_set_level(COL_R8, 1);
            gpio_set_level(COL_G1, 1); gpio_set_level(COL_G2, 1);
            gpio_set_level(COL_G3, 1); gpio_set_level(COL_G4, 1);
            gpio_set_level(COL_G5, 1); gpio_set_level(COL_G6, 1);
            gpio_set_level(COL_G7, 1); gpio_set_level(COL_G8, 1);

            // Paso 3: Activar columnas según screen[fila_actual]
            // ROJO  → cátodo rojo  de esa columna en LOW (GPIO=0)
            // VERDE → cátodo verde de esa columna en LOW (GPIO=0)
            // PELOTA → ambos rojo y verde (para crear efecto de mezcla)

            if (screen[fila_actual][0] == ROJO)  { gpio_set_level(COL_R1, 0); }
            if (screen[fila_actual][0] == VERDE)  { gpio_set_level(COL_G1, 0); }
            if (screen[fila_actual][0] == PELOTA) { gpio_set_level(COL_R1, 0); gpio_set_level(COL_G1, 0); }

            if (screen[fila_actual][1] == ROJO)  { gpio_set_level(COL_R2, 0); }
            if (screen[fila_actual][1] == VERDE)  { gpio_set_level(COL_G2, 0); }
            if (screen[fila_actual][1] == PELOTA) { gpio_set_level(COL_R2, 0); gpio_set_level(COL_G2, 0); }

            if (screen[fila_actual][2] == ROJO)  { gpio_set_level(COL_R3, 0); }
            if (screen[fila_actual][2] == VERDE)  { gpio_set_level(COL_G3, 0); }
            if (screen[fila_actual][2] == PELOTA) { gpio_set_level(COL_R3, 0); gpio_set_level(COL_G3, 0); }

            if (screen[fila_actual][3] == ROJO)  { gpio_set_level(COL_R4, 0); }
            if (screen[fila_actual][3] == VERDE)  { gpio_set_level(COL_G4, 0); }
            if (screen[fila_actual][3] == PELOTA) { gpio_set_level(COL_R4, 0); gpio_set_level(COL_G4, 0); }

            if (screen[fila_actual][4] == ROJO)  { gpio_set_level(COL_R5, 0); }
            if (screen[fila_actual][4] == VERDE)  { gpio_set_level(COL_G5, 0); }
            if (screen[fila_actual][4] == PELOTA) { gpio_set_level(COL_R5, 0); gpio_set_level(COL_G5, 0); }

            if (screen[fila_actual][5] == ROJO)  { gpio_set_level(COL_R6, 0); }
            if (screen[fila_actual][5] == VERDE)  { gpio_set_level(COL_G6, 0); }
            if (screen[fila_actual][5] == PELOTA) { gpio_set_level(COL_R6, 0); gpio_set_level(COL_G6, 0); }

            if (screen[fila_actual][6] == ROJO)  { gpio_set_level(COL_R7, 0); }
            if (screen[fila_actual][6] == VERDE)  { gpio_set_level(COL_G7, 0); }
            if (screen[fila_actual][6] == PELOTA) { gpio_set_level(COL_R7, 0); gpio_set_level(COL_G7, 0); }

            if (screen[fila_actual][7] == ROJO)  { gpio_set_level(COL_R8, 0); }
            if (screen[fila_actual][7] == VERDE)  { gpio_set_level(COL_G8, 0); }
            if (screen[fila_actual][7] == PELOTA) { gpio_set_level(COL_R8, 0); gpio_set_level(COL_G8, 0); }

            // Paso 4: Activar la fila actual
            if (fila_actual == 0) { gpio_set_level(ROW1, 1); }
            if (fila_actual == 1) { gpio_set_level(ROW2, 1); }
            if (fila_actual == 2) { gpio_set_level(ROW3, 1); }
            if (fila_actual == 3) { gpio_set_level(ROW4, 1); }
            if (fila_actual == 4) { gpio_set_level(ROW5, 1); }
            if (fila_actual == 5) { gpio_set_level(ROW6, 1); }
            if (fila_actual == 6) { gpio_set_level(ROW7, 1); }
            if (fila_actual == 7) { gpio_set_level(ROW8, 1); }

            // Paso 5: Avanzar a la siguiente fila
            fila_actual = (fila_actual + 1) % 8;
        }

        // ============================================================
        // LÓGICA DEL JUEGO (cada 200ms)
        // ============================================================
        if (bandera_tick) {
            bandera_tick = false;

            if (estado == ESTADO_JUGANDO) {

                // -------------------------------------------------------
                // MOVER PALETA ROJA con el botón (hacia abajo)
                // Si se presionó el botón → mover 1 fila hacia abajo
                // Si llega al borde inferior → vuelve al inicio (fila 0)
                // -------------------------------------------------------
                if (bandera_boton) {
                    bandera_boton = false;
                    paleta_roja_fila++;
                    if (paleta_roja_fila > 7) {
                        paleta_roja_fila = 0;
                    }
                }

                // -------------------------------------------------------
                // MOVER PALETA VERDE automáticamente (sigue a la pelota)
                // La paleta verde intenta alinearse con la pelota
                // -------------------------------------------------------
                if (pelota_fila < paleta_verde_fila) {
                    paleta_verde_fila--;
                } else if (pelota_fila > paleta_verde_fila) {
                    paleta_verde_fila++;
                }
                // Asegurar que la paleta verde esté dentro de los límites
                if (paleta_verde_fila < 0) paleta_verde_fila = 0;
                if (paleta_verde_fila > 7) paleta_verde_fila = 7;

                // -------------------------------------------------------
                // MOVER LA PELOTA
                // -------------------------------------------------------
                int nueva_fila = pelota_fila + dir_fila;
                int nueva_col  = pelota_col + dir_col;

                // Rebote en paredes superior e inferior
                if (nueva_fila < 0 || nueva_fila > 7) {
                    dir_fila = -dir_fila;
                    nueva_fila = pelota_fila + dir_fila;
                }

                // Rebote en paleta izquierda (columna 0)
                if (nueva_col == 0) {
                    // Verificar si la pelota golpea la paleta roja
                    if (pelota_fila >= paleta_roja_fila - 1 && 
                        pelota_fila <= paleta_roja_fila + 1) {
                        // Golpe exitoso - rebotar
                        dir_col = -dir_col;
                        nueva_col = pelota_col + dir_col;
                        
                        // Cambiar dirección vertical basado en dónde golpeó
                        if (pelota_fila < paleta_roja_fila) {
                            dir_fila = -1;
                        } else if (pelota_fila > paleta_roja_fila) {
                            dir_fila = 1;
                        }
                    } else {
                        // Punto para el jugador verde (derecha)
                        puntos_verde++;
                        color_punto = VERDE;
                        estado = ESTADO_PUNTO;
                        ticks_animacion = 0;
                        estado_parpadeo = false;
                        
                        if (puntos_verde >= 5) {
                            estado = ESTADO_GAMEOVER;
                        }
                        continue; // Saltar el resto del tick
                    }
                }
                // Rebote en paleta derecha (columna 7)
                else if (nueva_col == 7) {
                    // Verificar si la pelota golpea la paleta verde
                    if (pelota_fila >= paleta_verde_fila - 1 && 
                        pelota_fila <= paleta_verde_fila + 1) {
                        // Golpe exitoso - rebotar
                        dir_col = -dir_col;
                        nueva_col = pelota_col + dir_col;
                        
                        // Cambiar dirección vertical basado en dónde golpeó
                        if (pelota_fila < paleta_verde_fila) {
                            dir_fila = -1;
                        } else if (pelota_fila > paleta_verde_fila) {
                            dir_fila = 1;
                        }
                    } else {
                        // Punto para el jugador rojo (izquierda)
                        puntos_rojo++;
                        color_punto = ROJO;
                        estado = ESTADO_PUNTO;
                        ticks_animacion = 0;
                        estado_parpadeo = false;
                        
                        if (puntos_rojo >= 5) {
                            estado = ESTADO_GAMEOVER;
                        }
                        continue; // Saltar el resto del tick
                    }
                }
                
                // Actualizar posición de la pelota
                pelota_fila = nueva_fila;
                pelota_col = nueva_col;
                
                // Asegurar que la pelota esté dentro de los límites
                if (pelota_fila < 0) pelota_fila = 0;
                if (pelota_fila > 7) pelota_fila = 7;
                if (pelota_col < 0) pelota_col = 0;
                if (pelota_col > 7) pelota_col = 7;

                // -------------------------------------------------------
                // DIBUJAR EL FRAME EN EL BUFFER
                // -------------------------------------------------------

                // Limpiar todo el buffer
                for (int i = 0; i < 8; i++) {
                    for (int j = 0; j < 8; j++) {
                        screen[i][j] = APAGADO;
                    }
                }

                // Dibujar la paleta roja (columna 0, 3 LEDs de alto)
                if (paleta_roja_fila == 0) {
                    screen[0][0] = ROJO;
                    screen[1][0] = ROJO;
                } else if (paleta_roja_fila == 7) {
                    screen[6][0] = ROJO;
                    screen[7][0] = ROJO;
                } else {
                    screen[paleta_roja_fila - 1][0] = ROJO;
                    screen[paleta_roja_fila][0] = ROJO;
                    screen[paleta_roja_fila + 1][0] = ROJO;
                }

                // Dibujar la paleta verde (columna 7, 3 LEDs de alto)
                if (paleta_verde_fila == 0) {
                    screen[0][7] = VERDE;
                    screen[1][7] = VERDE;
                } else if (paleta_verde_fila == 7) {
                    screen[6][7] = VERDE;
                    screen[7][7] = VERDE;
                } else {
                    screen[paleta_verde_fila - 1][7] = VERDE;
                    screen[paleta_verde_fila][7] = VERDE;
                    screen[paleta_verde_fila + 1][7] = VERDE;
                }

                // Dibujar la pelota
                screen[pelota_fila][pelota_col] = PELOTA;

            } else if (estado == ESTADO_PUNTO || estado == ESTADO_GAMEOVER) {

                // -------------------------------------------------------
                // ANIMACIÓN DE PUNTO → parpadeo del color del ganador
                // ANIMACIÓN DE GAME OVER → parpadeo más rápido
                // -------------------------------------------------------
                ticks_animacion++;
                estado_parpadeo = !estado_parpadeo;

                if (estado_parpadeo) {
                    // Llenar pantalla con el color del resultado
                    uint8_t color = (estado == ESTADO_PUNTO) ? color_punto : 
                                   (puntos_rojo >= 5 ? ROJO : VERDE);
                    
                    for (int i = 0; i < 8; i++) {
                        for (int j = 0; j < 8; j++) {
                            screen[i][j] = color;
                        }
                    }
                } else {
                    // Apagar toda la pantalla
                    for (int i = 0; i < 8; i++) {
                        for (int j = 0; j < 8; j++) {
                            screen[i][j] = APAGADO;
                        }
                    }
                }

                if (ticks_animacion >= TICKS_ANIMACION) {
                    if (estado == ESTADO_PUNTO) {
                        // Animación terminada → continuar juego
                        estado = ESTADO_JUGANDO;
                        ticks_animacion = 0;
                        estado_parpadeo = false;
                        
                        // Resetear pelota al centro
                        pelota_fila = 3;
                        pelota_col = 3;
                        
                        // Generar nueva dirección aleatoria para la pelota
                        timer_get_counter_value(TIMER_GROUP_0, TIMER_1, &valor_timer);
                        if (valor_timer % 2 == 0) {
                            dir_fila = 1;
                        } else {
                            dir_fila = -1;
                        }
                        if ((valor_timer / 2) % 2 == 0) {
                            dir_col = 1;
                        } else {
                            dir_col = -1;
                        }
                        
                        // Asegurar que la dirección horizontal apunte hacia el perdedor
                        if (color_punto == ROJO && dir_col == 1) dir_col = -1;
                        if (color_punto == VERDE && dir_col == -1) dir_col = 1;
                        
                    } else if (estado == ESTADO_GAMEOVER) {
                        // Game over - reset completo del juego
                        estado = ESTADO_JUGANDO;
                        puntos_rojo = 0;
                        puntos_verde = 0;
                        paleta_roja_fila = 3;
                        paleta_verde_fila = 3;
                        pelota_fila = 3;
                        pelota_col = 3;
                        dir_fila = 1;
                        dir_col = 1;
                        
                        ticks_animacion = 0;
                        estado_parpadeo = false;
                        
                        // Limpiar pantalla
                        for (int i = 0; i < 8; i++) {
                            for (int j = 0; j < 8; j++) {
                                screen[i][j] = APAGADO;
                            }
                        }
                    }
                }
            }
        }
    }
}