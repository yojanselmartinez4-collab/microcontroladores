#include <stdio.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "driver/gpio.h"

/* ========================= ESTADOS ========================= */
typedef enum {
    ST_INICIO = 0,
    ST_DESCONOCIDO,
    ST_CERRANDO,
    ST_ABRIENDO,
    ST_CERRADO,
    ST_ABIERTO,
    ST_PARADO_OBJETO,
    ST_PARADO_USUARIO,
    ST_ERROR
} estado_porton_t;

/* ========================= SALIDAS/ENTRADAS ========================= */
typedef struct {
    uint8_t fca;
    uint8_t fcc;
    uint8_t ftc;
    uint8_t bc;
    uint8_t ba;
    uint8_t bs;
    uint8_t be;
    uint8_t pp;

    uint8_t mc;
    uint8_t ma;
    uint8_t lamp;
    uint8_t buzzer;
} puertos_t;

static puertos_t señales;

/* ========================= MAPEO GPIO ========================= */
#define PIN_FCA         GPIO_NUM_34
#define PIN_FCC         GPIO_NUM_35
#define PIN_FTC         GPIO_NUM_32
#define PIN_BE          GPIO_NUM_33
#define PIN_PP          GPIO_NUM_25

#define PIN_MC          GPIO_NUM_26
#define PIN_MA          GPIO_NUM_27
#define PIN_LAMP        GPIO_NUM_14
#define PIN_BUZZER      GPIO_NUM_12

/* ========================= CONFIGURACIÓN ========================= */
#define ACTIVO          1
#define INACTIVO        0

#define TIEMPO_MOV_MS   30000
#define TICK_FSM_MS     20

/* ========================= VARIABLES GLOBALES ========================= */
static estado_porton_t estado_actual   = ST_INICIO;
static estado_porton_t estado_siguiente = ST_INICIO;
static estado_porton_t estado_previo   = ST_PARADO_USUARIO;

static TimerHandle_t temporizador_apertura = NULL;
static TimerHandle_t temporizador_cierre   = NULL;

static volatile bool flag_timeout_abrir  = false;
static volatile bool flag_timeout_cerrar = false;

static bool en_recuperacion = false;
static uint8_t pp_anterior = 0;
static uint8_t evento_pp = 0;

/* ========================= PROTOTIPOS ========================= */
static void inicializar_gpio(void);
static void leer_entradas(void);
static void actualizar_salidas(void);
static void ejecutar_fsm(void);

static void estado_inicio(void);
static void estado_desconocido(void);
static void estado_cerrando(void);
static void estado_abriendo(void);
static void estado_cerrado(void);
static void estado_abierto(void);
static void estado_parado_objeto(void);
static void estado_parado_usuario(void);
static void estado_error(void);

static void activar_timeout_abrir(void);
static void detener_timeout_abrir(void);
static void activar_timeout_cerrar(void);
static void detener_timeout_cerrar(void);

/* ========================= CALLBACKS TIMERS ========================= */
static void callback_timeout_abrir(TimerHandle_t timer)
{
    (void)timer;
    flag_timeout_abrir = true;
}

static void callback_timeout_cerrar(TimerHandle_t timer)
{
    (void)timer;
    flag_timeout_cerrar = true;
}

/* ========================= CONTROL DE TIMERS ========================= */
static void activar_timeout_abrir(void)
{
    flag_timeout_abrir = false;
    if (temporizador_apertura != NULL) {
        xTimerStop(temporizador_apertura, 0);
        xTimerChangePeriod(temporizador_apertura, pdMS_TO_TICKS(TIEMPO_MOV_MS), 0);
        xTimerStart(temporizador_apertura, 0);
    }
}

static void detener_timeout_abrir(void)
{
    flag_timeout_abrir = false;
    if (temporizador_apertura != NULL) {
        xTimerStop(temporizador_apertura, 0);
    }
}

static void activar_timeout_cerrar(void)
{
    flag_timeout_cerrar = false;
    if (temporizador_cierre != NULL) {
        xTimerStop(temporizador_cierre, 0);
        xTimerChangePeriod(temporizador_cierre, pdMS_TO_TICKS(TIEMPO_MOV_MS), 0);
        xTimerStart(temporizador_cierre, 0);
    }
}

static void detener_timeout_cerrar(void)
{
    flag_timeout_cerrar = false;
    if (temporizador_cierre != NULL) {
        xTimerStop(temporizador_cierre, 0);
    }
}

/* ========================= LÓGICA FSM ========================= */
static void ejecutar_fsm(void)
{
    leer_entradas();

    estado_siguiente = estado_actual;

    evento_pp = (señales.pp == 1 && pp_anterior == 0) ? 1 : 0;
    pp_anterior = señales.pp;

    switch (estado_actual) {
        case ST_INICIO:          estado_inicio(); break;
        case ST_DESCONOCIDO:     estado_desconocido(); break;
        case ST_CERRANDO:        estado_cerrando(); break;
        case ST_ABRIENDO:        estado_abriendo(); break;
        case ST_CERRADO:         estado_cerrado(); break;
        case ST_ABIERTO:         estado_abierto(); break;
        case ST_PARADO_OBJETO:   estado_parado_objeto(); break;
        case ST_PARADO_USUARIO:  estado_parado_usuario(); break;
        case ST_ERROR:           estado_error(); break;
        default:                 estado_siguiente = ST_ERROR; break;
    }

    estado_previo = estado_actual;
    estado_actual = estado_siguiente;

    actualizar_salidas();
}

/* ========================= IMPLEMENTACIÓN DE ESTADOS ========================= */
static void estado_inicio(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    en_recuperacion = false;
    detener_timeout_abrir();
    detener_timeout_cerrar();

    estado_siguiente = ST_DESCONOCIDO;
}

static void estado_desconocido(void)
{
    señales.mc = ACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = ACTIVO;

    activar_timeout_cerrar();

    if (señales.fcc) {
        detener_timeout_cerrar();
        en_recuperacion = false;
        estado_siguiente = ST_CERRADO;
    } else if (flag_timeout_cerrar) {
        detener_timeout_cerrar();
        estado_siguiente = ST_ERROR;
    }
}

static void estado_cerrando(void)
{
    señales.mc = ACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = ACTIVO;

    if (!xTimerIsTimerActive(temporizador_cierre)) {
        activar_timeout_cerrar();
    }

    if (señales.fcc) {
        señales.mc = INACTIVO;
        detener_timeout_cerrar();
        detener_timeout_abrir();
        en_recuperacion = false;
        estado_siguiente = ST_CERRADO;
    } else if (señales.ftc) {
        detener_timeout_cerrar();
        estado_siguiente = ST_PARADO_OBJETO;
    } else if (evento_pp) {
        detener_timeout_cerrar();
        estado_siguiente = ST_PARADO_USUARIO;
    } else if (flag_timeout_cerrar) {
        detener_timeout_cerrar();
        en_recuperacion = true;
        activar_timeout_abrir();
        estado_siguiente = ST_ABRIENDO;
    }
}

static void estado_abriendo(void)
{
    señales.mc = INACTIVO;
    señales.ma = ACTIVO;
    señales.lamp = ACTIVO;
    señales.buzzer = ACTIVO;

    if (!xTimerIsTimerActive(temporizador_apertura)) {
        activar_timeout_abrir();
    }

    if (señales.fca) {
        señales.ma = INACTIVO;
        detener_timeout_abrir();
        detener_timeout_cerrar();
        en_recuperacion = false;
        estado_siguiente = ST_ABIERTO;
    } else if (evento_pp) {
        detener_timeout_abrir();
        estado_siguiente = ST_PARADO_USUARIO;
    } else if (flag_timeout_abrir) {
        detener_timeout_abrir();
        en_recuperacion = true;
        activar_timeout_cerrar();
        estado_siguiente = ST_CERRANDO;
    }
}

static void estado_cerrado(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    detener_timeout_abrir();
    detener_timeout_cerrar();

    if (evento_pp) {
        en_recuperacion = false;
        activar_timeout_abrir();
        estado_siguiente = ST_ABRIENDO;
    }
}

static void estado_abierto(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    detener_timeout_abrir();
    detener_timeout_cerrar();

    if (evento_pp) {
        en_recuperacion = false;
        activar_timeout_cerrar();
        estado_siguiente = ST_CERRANDO;
    }
}

static void estado_parado_objeto(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    detener_timeout_abrir();
    detener_timeout_cerrar();

    if (evento_pp) {
        en_recuperacion = false;
        activar_timeout_abrir();
        estado_siguiente = ST_ABRIENDO;
    }
}

static void estado_parado_usuario(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    detener_timeout_abrir();
    detener_timeout_cerrar();

    if (evento_pp) {
        en_recuperacion = false;

        if (estado_previo == ST_CERRANDO) {
            activar_timeout_abrir();
            estado_siguiente = ST_ABRIENDO;
        } else {
            activar_timeout_cerrar();
            estado_siguiente = ST_CERRANDO;
        }
    }
}

static void estado_error(void)
{
    señales.mc = INACTIVO;
    señales.ma = INACTIVO;
    señales.lamp = INACTIVO;
    señales.buzzer = INACTIVO;

    detener_timeout_abrir();
    detener_timeout_cerrar();
    en_recuperacion = false;

    if (señales.be) {
        estado_siguiente = ST_INICIO;
    }
}

/* ========================= CONFIGURACIÓN GPIO ========================= */
static void inicializar_gpio(void)
{
    gpio_config_t config_in = {
        .pin_bit_mask = (1ULL << PIN_FCA) |
                        (1ULL << PIN_FCC) |
                        (1ULL << PIN_FTC) |
                        (1ULL << PIN_BE)  |
                        (1ULL << PIN_PP),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&config_in);

    gpio_config_t config_out = {
        .pin_bit_mask = (1ULL << PIN_MC) |
                        (1ULL << PIN_MA) |
                        (1ULL << PIN_LAMP) |
                        (1ULL << PIN_BUZZER),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&config_out);

    gpio_set_level(PIN_MC, 0);
    gpio_set_level(PIN_MA, 0);
    gpio_set_level(PIN_LAMP, 0);
    gpio_set_level(PIN_BUZZER, 0);
}

static void leer_entradas(void)
{
    señales.fca = !gpio_get_level(PIN_FCA);
    señales.fcc = !gpio_get_level(PIN_FCC);
    señales.ftc = !gpio_get_level(PIN_FTC);
    señales.be  = !gpio_get_level(PIN_BE);
    señales.pp  = !gpio_get_level(PIN_PP);

    señales.bc = 0;
    señales.ba = 0;
    señales.bs = 0;
}

static void actualizar_salidas(void)
{
    uint8_t salida_mc = señales.mc ? 1 : 0;
    uint8_t salida_ma = señales.ma ? 1 : 0;

    if (salida_mc && salida_ma) {
        salida_mc = 0;
        salida_ma = 0;
    }

    gpio_set_level(PIN_MC, salida_mc);
    gpio_set_level(PIN_MA, salida_ma);
    gpio_set_level(PIN_LAMP, señales.lamp ? 1 : 0);
    gpio_set_level(PIN_BUZZER, señales.buzzer ? 1 : 0);
}

/* ========================= TAREA PRINCIPAL ========================= */
static void tarea_porton(void *param)
{
    (void)param;

    for (;;) {
        ejecutar_fsm();
        vTaskDelay(pdMS_TO_TICKS(TICK_FSM_MS));
    }
}

/* ========================= app_main ========================= */
void app_main(void)
{
    inicializar_gpio();

    temporizador_apertura = xTimerCreate(
        "open_guard",
        pdMS_TO_TICKS(TIEMPO_MOV_MS),
        pdFALSE,
        NULL,
        callback_timeout_abrir
    );

    temporizador_cierre = xTimerCreate(
        "close_guard",
        pdMS_TO_TICKS(TIEMPO_MOV_MS),
        pdFALSE,
        NULL,
        callback_timeout_cerrar
    );

    xTaskCreate(tarea_porton, "tarea_porton", 4096, NULL, 10, NULL);
}