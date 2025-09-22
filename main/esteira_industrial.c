// Esteira Industrial (ESP32 + FreeRTOS) — 4 tasks com touch ISR
// - ENC_SENSE (periódica 5 ms) -> notifica SPD_CTRL
// - SPD_CTRL (hard RT) -> controle PI simulado, trata HMI (soft) se solicitado
// - SORT_ACT (hard RT, evento Touch B) -> aciona "desviador"
// - SAFETY_TASK (hard RT, evento Touch D) -> E-stop
// Compilado com ESP-IDF 5.5.1
// Autores: Felipe Viel, Elizabete Lucindo, Lemuel Andrey e Marilia Hentz

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "driver/touch_pad.h"

#define TAG "ESTEIRA"

// ====== Mapeamento dos touch pads ======
#define TP_OBJ   TOUCH_PAD_NUM7   // Sort
#define TP_HMI   TOUCH_PAD_NUM8   // HMI
#define TP_ESTOP TOUCH_PAD_NUM9   // E-stop

// ====== Periodicidade, prioridades, stack ======
#define ENC_T_MS        5
#define PRIO_ESTOP      5
#define PRIO_ENC        4
#define PRIO_CTRL       3
#define PRIO_SORT       3
#define STK             3072

// ====== Deadlines ======
#define DLINE_ENC_US   (5000)
#define DLINE_CTRL_US  (10000)
#define DLINE_SORT_US  (10000)
#define DLINE_SAFE_US  (5000)

// ====== Handles/IPC ======
static TaskHandle_t hENC = NULL, hCTRL = NULL, hSORT = NULL, hSAFE = NULL;

// Notificação ENC->CTRL (direct-to-task notification)
static TaskHandle_t hCtrlNotify = NULL;

// Fila de eventos para o SORT_ACT
typedef struct {
    int64_t t_evt_us; // timestamp do toque (para logging/latência)
} sort_evt_t;
static QueueHandle_t qSort = NULL;

// Semáforos para E-stop e HMI
static SemaphoreHandle_t semEStop = NULL;
static SemaphoreHandle_t semHMI = NULL;

// Estado "simulado" da esteira
typedef struct {
    float rpm;
    float pos_mm;
    float set_rpm;
} belt_state_t;

static belt_state_t g_belt = { .rpm = 0.f, .pos_mm = 0.f, .set_rpm = 120.0f };

// ====== Contadores de misses ======
static volatile uint32_t misses_enc = 0;
static volatile uint32_t misses_ctrl = 0;
static volatile uint32_t misses_sort = 0;
static volatile uint32_t misses_safe = 0;

// ====== Util: busy loop previsível (~WCET) ======
static inline void cpu_tight_loop_us(uint32_t us) {
    int64_t start = esp_timer_get_time(); // Marca tempo inicial
    while ((esp_timer_get_time() - start) < us) {
        __asm__ __volatile__("nop"); // Instrução NOP para manter loop ativo
    }
}

// ===== Log centralizado =====
static void log_task(const char* task_name, int64_t t_evt, int64_t t_start, int64_t t_end, uint32_t *misses, int64_t deadline_us) {
    int64_t latency = t_start - t_evt;  
    int64_t dur = t_end - t_start;      
    if (dur > deadline_us) (*misses)++; // Conta falhas se passar do deadline

    // Registro formatado no log
    ESP_LOGI(TAG, "[%s] Evento=%lld | Início=%lld | Fim=%lld | Latência=%lld us | Duração=%lld us | Misses=%u",
             task_name, (long long)t_evt, (long long)t_start, (long long)t_end,
             (long long)latency, (long long)dur, (unsigned)(*misses));
}

// ====== ENC_SENSE (periódica 5 ms): estima velocidade/posição ======
static void task_enc_sense(void *arg) {
    TickType_t next = xTaskGetTickCount();   
    TickType_t T = pdMS_TO_TICKS(ENC_T_MS);  
    if (T == 0) T = 1;

    for (;;) {
        // Atualiza RPM e posição
        float err = g_belt.set_rpm - g_belt.rpm;
        g_belt.rpm += 0.05f * err; // Ajuste incremental da velocidade
        g_belt.pos_mm += (g_belt.rpm / 60.0f) * (ENC_T_MS / 1000.0f) * 100.0f;
        if (g_belt.rpm < 0) g_belt.rpm = 0;
        if (g_belt.rpm > 200) g_belt.rpm = 200;

        cpu_tight_loop_us(700); // Simula carga de processamento

        // Notifica controlador
        if (hCtrlNotify) xTaskNotifyGive(hCtrlNotify);

        vTaskDelayUntil(&next, T);
    }
}

// ====== SPD_CTRL (encadeada): controle PI simulado + HMI (soft) ======    
static void task_spd_ctrl(void *arg) {
    float kp = 0.4f, ki = 0.1f, integ = 0.f;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t_evt = esp_timer_get_time(); // Evento: notificação ENC

        // Calcula erro e aplica controle PI para atualizar o setpoint
        int64_t t_start = esp_timer_get_time();
        float err = g_belt.set_rpm - g_belt.rpm;
        integ += err * (ENC_T_MS / 1000.0f);
        float u = kp * err + ki * integ;
        g_belt.set_rpm += 0.1f * u;
        if (g_belt.set_rpm < 0) g_belt.set_rpm = 0;
        if (g_belt.set_rpm > 200) g_belt.set_rpm = 200;

        cpu_tight_loop_us(1200);

        // Log apenas se HMI solicitado
        if (xSemaphoreTake(semHMI, 0) == pdTRUE) {
            int64_t t_end = esp_timer_get_time();
            printf("HMI -> Velocidade: %.1f RPM | Setpoint: %.1f RPM | Posição: %.1f mm\n",
                   g_belt.rpm, g_belt.set_rpm, g_belt.pos_mm);
            cpu_tight_loop_us(400);
            log_task("CTRL", t_evt, t_start, t_end, &misses_ctrl, DLINE_CTRL_US);
        }
    }
}

// ====== SORT_ACT (evento Touch B): aciona "desviador" no tempo certo ======
static void task_sort_act(void *arg) {
    sort_evt_t ev;

    for (;;) {
        if (xQueueReceive(qSort, &ev, portMAX_DELAY) == pdTRUE) {
            int64_t t_start = esp_timer_get_time();
            cpu_tight_loop_us(700); 
            int64_t t_end = esp_timer_get_time();
            log_task("SORT", ev.t_evt_us, t_start, t_end, &misses_sort, DLINE_SORT_US);
        }
    }
}

// ====== SAFETY_TASK (evento Touch D): E-stop ======
static void task_safety(void *arg) {
    for (;;) {
        if (xSemaphoreTake(semEStop, portMAX_DELAY) == pdTRUE) {
            int64_t t_start = esp_timer_get_time();
            g_belt.set_rpm = 0.f;
            cpu_tight_loop_us(900);
            int64_t t_end = esp_timer_get_time();
            log_task("SAFETY", t_start, t_start, t_end, &misses_safe, DLINE_SAFE_US);
        }
    }
}

// ===== ISR Touch =====
void IRAM_ATTR touch_isr_handler(void* arg) {
    uint32_t pad_intr = touch_pad_get_status();
    touch_pad_clear_status();
    int64_t now = esp_timer_get_time();
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Detecta qual touch pad foi acionado e sinaliza as tarefas correspondentes
    if (pad_intr & BIT(TP_OBJ)) {
        sort_evt_t ev = { .t_evt_us = now };
        xQueueSendFromISR(qSort, &ev, &xHigherPriorityTaskWoken);
    }

    if (pad_intr & BIT(TP_HMI)) {
        xSemaphoreGiveFromISR(semHMI, &xHigherPriorityTaskWoken);
    }

    if (pad_intr & BIT(TP_ESTOP)) {
        xSemaphoreGiveFromISR(semEStop, &xHigherPriorityTaskWoken);
    }

    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

// ===== Touch Init =====
void touch_init() {
    // Inicializa os touch pads
    touch_pad_init();
    touch_pad_set_fsm_mode(TOUCH_FSM_MODE_TIMER);
    touch_pad_set_voltage(TOUCH_HVOLT_2V7, TOUCH_LVOLT_0V5, TOUCH_HVOLT_ATTEN_1V);
    touch_pad_config(TP_OBJ, 0);
    touch_pad_config(TP_HMI, 0);
    touch_pad_config(TP_ESTOP, 0);

    // Ajusta os thresholds de detecção
    uint16_t val;
    touch_pad_read(TP_OBJ, &val); touch_pad_set_thresh(TP_OBJ, val * 2 / 3);
    touch_pad_read(TP_HMI, &val); touch_pad_set_thresh(TP_HMI, val * 2 / 3);
    touch_pad_read(TP_ESTOP, &val); touch_pad_set_thresh(TP_ESTOP, val * 2 / 3);

    touch_pad_isr_register(touch_isr_handler, NULL);
    touch_pad_intr_enable();
    touch_pad_sw_start();
}

// ====== app_main ======
void app_main(void) {
    ESP_LOGI(TAG, "=== Sistema Esteira Industrial iniciado ===");

    // Inicializa recursos do sistema
    semEStop = xSemaphoreCreateBinary();
    semHMI   = xSemaphoreCreateBinary();
    qSort    = xQueueCreate(10, sizeof(sort_evt_t));

    touch_init();

    // Tarefas principais do sistema
    xTaskCreatePinnedToCore(task_safety,   "SAFETY",   STK, NULL, PRIO_ESTOP, &hSAFE, 0);
    xTaskCreatePinnedToCore(task_enc_sense,"ENC_SENSE",STK, NULL, PRIO_ENC,   &hENC,  0);
    xTaskCreatePinnedToCore(task_spd_ctrl, "SPD_CTRL", STK, NULL, PRIO_CTRL,  &hCTRL, 0);
    hCtrlNotify = hCTRL;
    xTaskCreatePinnedToCore(task_sort_act, "SORT_ACT", STK, NULL, PRIO_SORT,  &hSORT, 0);
}