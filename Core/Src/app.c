/*
 * app.c - EMG assistive switch, FreeRTOS firmware skeleton
 * ECED 4402 final project
 *
 * Tasks (highest priority first):
 *   Safety      - e-stop, signal faults, immediate stoppage of program
 *   Filter      - ADC blocks -> DC removal -> RMS envelope
 *   Classifier  - calibration, threshold, gesture detection
 *   Actuator    - output LED ("lamp") and servo
 *   Supervisor  - UART commands, mode changes
 *   Diagnostics - 1 Hz status, run-time stats, stack use
 *
 * RTOS services used:
 *   task notifications (ISR -> task), queues (task -> task),
 *   mutex (UART), event group (mode/fault), software timer (heartbeat LED)
 */
#include "app.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "timers.h"

#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>

/* ---- CubeMX handles (defined in main.c) ---- */
extern ADC_HandleTypeDef  hadc1;
extern TIM_HandleTypeDef  htim2;   /* ADC trigger, 1 kHz */
extern TIM_HandleTypeDef  htim3;   /* servo PWM, 50 Hz */
extern TIM_HandleTypeDef  htim5;   /* run-time stats, 10 kHz */
extern UART_HandleTypeDef huart2;  /* ST-Link serial port */

/* ================= Tunable parameters ================= */
#define BLOCK_LEN          32u                     /* samples per half-buffer */
#define ADC_BUF_LEN        (2u * BLOCK_LEN)        /* DMA circular buffer */
#define BLOCK_MS           32u                     /* block length in ms */

#define ADC_FULL_SCALE     4095u
#define SAT_LOW            20u                     /* near 0 V = saturated */
#define SAT_HIGH           (ADC_FULL_SCALE - 20u)  /* near 3.3 V = saturated */
#define FLAT_P2P           4u                      /* smaller swing = flat line */
#define FAULT_BLOCKS       16u                     /* ~0.5 s of bad signal */

#define DC_ALPHA           0.001f                  /* slow DC baseline tracker */
#define ENV_ALPHA          0.45f                   /* envelope smoothing, ~50 ms */

#define CAL_BLOCKS         94u                     /* ~3 s per calibration step */
#define THR_FRACTION       0.4f                    /* threshold position, rest to squeeze */
#define RELEASE_RATIO      0.8f                    /* release below 80% threshold */
#define ONSET_BLOCKS       2u                      /* blocks above threshold to start */
#define SHORT_MAX_MS       700u                    /* longer = long hold */

#define ACQ_TIMEOUT_MS     200u                    /* no ADC data = fault */

#define SERVO_US_A         1000u                   /* sweep start position */
#define SERVO_US_B         2000u                   /* sweep end position */
/* The servo moves in short bursts. We only read the EMG in the pauses between them. */
#define SWEEP_TICK_MS      30u                     /* time per servo step */
#define SWEEP_BURST_STEPS  3u                      /* steps per burst */
#define SWEEP_LISTEN_MS    200u                    /* quiet window to read EMG */
#define SWEEP_SETTLE_MS    70u                     /* ignore EMG after burst */
#define NOTCH_HZ           60.0f                   /* mains hum frequency */
#define NOTCH_Q            30.0f                   /* narrow notch */
#define SAMPLE_HZ          1000.0f
#define DOUBLE_GAP_MS      500u                    /* max gap in double squeeze */
#define SERVO_US_OFF       0u                      /* no pulse = servo off */

/* ================= Notification / event bits ================= */
#define N_ADC_HALF   (1u << 0)   /* Filter task  */
#define N_ADC_FULL   (1u << 1)

#define N_ESTOP      (1u << 0)   /* Safety task  */
#define N_SIG_FLAT   (1u << 1)
#define N_SIG_SAT    (1u << 2)

#define N_DIAG_FULL  (1u << 0)   /* Diag task    */

#define EV_MODE_IDLE   (1u << 0)
#define EV_MODE_CAL    (1u << 1)
#define EV_MODE_MAN    (1u << 2)
#define EV_MODE_AUTO   (1u << 3)
#define EV_MODE_MASK   (EV_MODE_IDLE | EV_MODE_CAL | EV_MODE_MAN | EV_MODE_AUTO)
#define EV_FAULT       (1u << 4)
#define EV_CALIBRATED  (1u << 5)

/* ================= Types ================= */
typedef enum { G_ONSET = 0, G_SHORT, G_LONG, G_DOUBLE } gesture_t;

typedef struct {
    gesture_t  type;
    TickType_t t_onset;      /* tick when the signal first crossed threshold */
    uint32_t   dur_ms;       /* squeeze length (0 for G_ONSET)               */
} gesture_msg_t;

typedef enum { F_NONE = 0, F_ESTOP, F_SIG_FLAT, F_SIG_SAT, F_ACQ_STALL } fault_t;

static const char *const fault_names[] = { "NONE", "ESTOP", "SIGNAL_FLAT", "SIGNAL_SAT", "ACQ_STALL" };

/* ================= RTOS objects ================= */
static TaskHandle_t hFilter, hClassifier, hActuator, hSafety, hSupervisor, hDiag;
static QueueHandle_t qEnv;        /* float envelope, Filter -> Classifier        */
static QueueHandle_t qGesture;    /* gesture_msg_t, Classifier -> Actuator       */
static QueueHandle_t qCmd;        /* uint8_t command, UART ISR -> Supervisor     */
static SemaphoreHandle_t mtxLog;  /* only one task uses the UART at a time */
static EventGroupHandle_t evSys;  /* mode and fault bits                         */
static TimerHandle_t tmrHeartbeat;/* LD2 blink: 500 ms normal, 100 ms fault      */

/* ================= Shared state ================= */
static uint16_t adc_buf[ADC_BUF_LEN];
static uint8_t  rx_byte;

static volatile uint32_t   g_estop_cycles;  /* how long the e-stop ISR took, in CPU cycles */
static volatile uint8_t    g_sweeping;      /* 1 while the servo sweep runs           */
static volatile TickType_t g_blank_until;  /* ignore gestures until this tick (the servo causes noise) */
static volatile uint8_t    g_lock;          /* 1 = outputs forced off (e-stop/fault) */
static volatile uint8_t    g_output_on;
static volatile uint32_t   g_servo_us;
static volatile float      g_env, g_thr, g_rest, g_squeeze;
static volatile TickType_t g_last_block_tick;
static volatile uint32_t   g_overruns, g_env_drops;
static volatile fault_t    g_fault;

/* ================= Logging ================= */
static void log_write(const char *s)
{
    if (xSemaphoreTake(mtxLog, pdMS_TO_TICKS(50)) != pdTRUE) return;
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 200);
    xSemaphoreGive(mtxLog);
}

static void log_printf(const char *fmt, ...)
{
    static char buf[160];   /* static to keep it off the stack; safe because we hold the mutex */
    if (xSemaphoreTake(mtxLog, pdMS_TO_TICKS(50)) != pdTRUE) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) {
        if (n >= (int)sizeof buf) n = (int)sizeof buf - 1;
        HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)n, 50);
    }
    xSemaphoreGive(mtxLog);
}

/* ================= Outputs ================= */
/* Interrupts are blocked for these few lines, so an e-stop can't happen
 * between checking the lock and writing the pin. */
static void output_set(uint8_t on)
{
    taskENTER_CRITICAL();
    if (g_lock) on = 0;
    HAL_GPIO_WritePin(OUT_LED_GPIO_Port, OUT_LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    g_output_on = on;
    taskEXIT_CRITICAL();
}

static void servo_set_us(uint32_t us)
{
    taskENTER_CRITICAL();
    if (g_lock) us = SERVO_US_OFF;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, us);
    g_servo_us = us;
    taskEXIT_CRITICAL();
}

/* Writes registers directly, so it is safe to call from an interrupt. */
static void outputs_off_raw(void)
{
    OUT_LED_GPIO_Port->BSRR = (uint32_t)OUT_LED_Pin << 16;   /* pin low */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    g_output_on = 0;
    g_servo_us  = 0;
}

/* ================= Mode helpers ================= */
static void set_mode(EventBits_t mode)
{
    xEventGroupClearBits(evSys, EV_MODE_MASK);
    xEventGroupSetBits(evSys, mode);
}

static const char *mode_name(EventBits_t ev)
{
    if (ev & EV_FAULT)     return "FAULT";
    if (ev & EV_MODE_CAL)  return "CAL";
    if (ev & EV_MODE_MAN)  return "MANUAL";
    if (ev & EV_MODE_AUTO) return "AUTO";
    return "IDLE";
}

/* Called from the Safety task only. */
static void enter_fault(fault_t f)
{
    if (xEventGroupGetBits(evSys) & EV_FAULT) return;   /* already in fault */

    taskENTER_CRITICAL();
    g_lock = 1;
    outputs_off_raw();
    taskEXIT_CRITICAL();

    g_fault = f;
    set_mode(EV_MODE_IDLE);
    xEventGroupSetBits(evSys, EV_FAULT);
    xTimerChangePeriod(tmrHeartbeat, pdMS_TO_TICKS(100), 0);
    log_printf("FAULT,code=%u,name=%s,tick=%lu\r\n",
               (unsigned)f, fault_names[f], (unsigned long)xTaskGetTickCount());
    {
        static const char *const ids[] = { "-", "FR-SAF-01", "FR-SAF-02", "FR-SAF-03", "FR-SAF-04" };
        if (f == F_ESTOP) {
            log_printf("TEST,%s,fault=%s,isr_cycles=%lu,isr_ns=%lu,outputs_off=%u\r\n",
                       ids[f], fault_names[f], (unsigned long)g_estop_cycles,
                       (unsigned long)(g_estop_cycles * 1000u / (SystemCoreClock / 1000000u)),
                       (unsigned)(g_output_on == 0u && g_servo_us == 0u));
        } else {
            log_printf("TEST,%s,fault=%s,outputs_off=%u\r\n",
                       ids[f], fault_names[f], (unsigned)(g_output_on == 0u && g_servo_us == 0u));
        }
    }
}

/* ================= Filter task ================= */
static void FilterTask(void *arg)
{
    (void)arg;
    float dc = 2048.0f;     /* tracks the 1.65 V bias */

    /* 60 Hz notch filter (a standard biquad) */
    const float w0 = 2.0f * 3.14159265f * NOTCH_HZ / SAMPLE_HZ;
    const float al = sinf(w0) / (2.0f * NOTCH_Q);
    const float a0 = 1.0f + al;
    const float nb0 = 1.0f / a0;
    const float nb1 = -2.0f * cosf(w0) / a0;
    const float na1 = nb1;                    /* same value as nb1 for a notch filter */
    const float na2 = (1.0f - al) / a0;
    float z1 = 0.0f, z2 = 0.0f;
    float ms = 0.0f;        /* smoothed average of the squared signal */
    uint32_t bad_flat = 0, bad_sat = 0;

    g_last_block_tick = xTaskGetTickCount();
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, ADC_BUF_LEN);
    HAL_TIM_Base_Start(&htim2);   /* TIM2 triggers the ADC at 1 kHz */

    for (;;) {
        uint32_t bits = 0;
        if (xTaskNotifyWait(0, N_ADC_HALF | N_ADC_FULL, &bits, pdMS_TO_TICKS(100)) != pdTRUE)
            continue;   /* no data yet; the Safety task will notice if this lasts */

        if ((bits & N_ADC_HALF) && (bits & N_ADC_FULL)) g_overruns++;

        for (uint32_t h = 0; h < 2u; h++) {
            if (!(bits & (h ? N_ADC_FULL : N_ADC_HALF))) continue;
            const uint16_t *p = &adc_buf[h ? BLOCK_LEN : 0u];

            uint16_t mn = 0xFFFFu, mx = 0u;
            float acc = 0.0f;
            for (uint32_t i = 0; i < BLOCK_LEN; i++) {
                uint16_t s = p[i];
                if (s < mn) mn = s;
                if (s > mx) mx = s;
                dc += DC_ALPHA * ((float)s - dc);
                float x = (float)s - dc;
                float y = nb0 * x + z1;
                z1 = nb1 * x - na1 * y + z2;
                z2 = nb0 * x - na2 * y;
                acc += y * y;
            }

            ms += ENV_ALPHA * (acc / (float)BLOCK_LEN - ms);
            float env = sqrtf(ms);

            g_env = env;
            g_last_block_tick = xTaskGetTickCount();

            bad_flat = ((uint16_t)(mx - mn) < FLAT_P2P) ? bad_flat + 1u : 0u;
            bad_sat  = (mn < SAT_LOW || mx > SAT_HIGH) ? bad_sat + 1u : 0u;
            if (bad_flat == FAULT_BLOCKS) xTaskNotify(hSafety, N_SIG_FLAT, eSetBits);
            if (bad_sat  == FAULT_BLOCKS) xTaskNotify(hSafety, N_SIG_SAT,  eSetBits);

            if (xQueueSend(qEnv, &env, 0) != pdTRUE) g_env_drops++;
        }
    }
}

/* ================= Classifier task ================= */
static void ClassifierTask(void *arg)
{
    (void)arg;
    enum { CAL_OFF, CAL_REST, CAL_SQUEEZE } cal = CAL_OFF;
    uint32_t cal_n = 0;
    float cal_sum = 0.0f;
    uint32_t above = 0;
    uint8_t active = 0;
    TickType_t t_on = 0, t_last_above = 0;
    uint8_t pend_short = 0;          /* a short squeeze waiting to see if a second one follows */
    TickType_t pend_t = 0, pend_onset = 0;
    uint32_t pend_dur = 0;
    float env;

    for (;;) {
        if (xQueueReceive(qEnv, &env, portMAX_DELAY) != pdTRUE) continue;
        EventBits_t ev = xEventGroupGetBits(evSys);

        if (ev & EV_FAULT) { active = 0; above = 0; pend_short = 0; cal = CAL_OFF; continue; }

        /* ---- Calibration: 3 s rest, then 3 s squeeze ---- */
        if (ev & EV_MODE_CAL) {
            if (cal == CAL_OFF) {
                cal = CAL_REST; cal_n = 0; cal_sum = 0.0f;
                log_write("CAL,step=rest,msg=Relax for 3 s\r\n");
            }
            cal_sum += env;
            cal_n++;
            if (cal_n >= CAL_BLOCKS) {
                if (cal == CAL_REST) {
                    g_rest = cal_sum / (float)cal_n;
                    cal = CAL_SQUEEZE; cal_n = 0; cal_sum = 0.0f;
                    log_write("CAL,step=squeeze,msg=Squeeze hard for 3 s\r\n");
                } else {
                    g_squeeze = cal_sum / (float)cal_n;
                    uint8_t ok = (g_squeeze > 2.0f * g_rest + 5.0f);
                    if (ok) {
                        g_thr = g_rest + THR_FRACTION * (g_squeeze - g_rest);
                        xEventGroupSetBits(evSys, EV_CALIBRATED);
                    }
                    log_printf("TEST,FR-CAL-01,rest=%lu,squeeze=%lu,thr=%lu,%s\r\n",
                               (unsigned long)g_rest, (unsigned long)g_squeeze,
                               (unsigned long)g_thr, ok ? "PASS" : "FAIL_LOW_CONTRAST");
                    cal = CAL_OFF;
                    set_mode(EV_MODE_IDLE);
                }
            }
            continue;
        }
        cal = CAL_OFF;

        /* ---- Gesture detection (manual or auto, calibrated only) ---- */
        if (!(ev & (EV_MODE_MAN | EV_MODE_AUTO)) || !(ev & EV_CALIBRATED)) {
            active = 0; above = 0; pend_short = 0;
            continue;
        }

        /* The servo adds electrical noise. Ignore the EMG while it moves
           (and briefly after) so the servo can't trigger itself. */
        if ((int32_t)(xTaskGetTickCount() - g_blank_until) < 0) {
            /* Pause detection: a squeeze in progress carries on and the
               double-squeeze timer waits. */
            if (pend_short) pend_t += pdMS_TO_TICKS(BLOCK_MS);
            continue;
        }

        /* Send a single short squeeze on only if no second squeeze starts
           within DOUBLE_GAP_MS. Don't time out while a squeeze is in
           progress, so a second squeeze is never cut off. */
        if (pend_short && !active && above == 0u &&
            (xTaskGetTickCount() - pend_t) > pdMS_TO_TICKS(DOUBLE_GAP_MS)) {
            pend_short = 0;
            gesture_msg_t m = { G_SHORT, pend_onset, pend_dur };
            xQueueSend(qGesture, &m, 0);
        }

        float thr = g_thr;
        if (!active) {
            if (env > thr) {
                if (above == 0u) t_on = xTaskGetTickCount();
                above++;
            } else {
                above = 0;
            }
            /* During a sweep we only see the EMG between bursts,
               so one block above threshold is enough. */
            if (above >= (g_sweeping ? 1u : ONSET_BLOCKS)) {
                active = 1;
                t_last_above = xTaskGetTickCount();
                gesture_msg_t m = { G_ONSET, t_on, 0u };
                xQueueSend(qGesture, &m, 0);
            }
        } else if (env >= RELEASE_RATIO * thr) {
            t_last_above = xTaskGetTickCount();
        } else {
            active = 0; above = 0;
            /* Measure up to the last block that was still above the release
               level, so a release during servo motion isn't counted late. */
            uint32_t dur_ms = (uint32_t)(t_last_above - t_on) * portTICK_PERIOD_MS;
            if (dur_ms > SHORT_MAX_MS) {
                if (pend_short) {               /* a short squeeze came first: send it too */
                    pend_short = 0;
                    gesture_msg_t s1 = { G_SHORT, pend_onset, pend_dur };
                    xQueueSend(qGesture, &s1, 0);
                }
                gesture_msg_t m = { G_LONG, t_on, dur_ms };
                xQueueSend(qGesture, &m, 0);
            } else if (pend_short) {            /* second short squeeze, close enough = double */
                pend_short = 0;
                gesture_msg_t m = { G_DOUBLE, pend_onset, dur_ms };
                xQueueSend(qGesture, &m, 0);
            } else {
                pend_short = 1;
                pend_t = xTaskGetTickCount();
                pend_onset = t_on;
                pend_dur = dur_ms;
            }
        }
    }
}

/* ================= Actuator task ================= */
/* Sweep state: lives in the Actuator task only. */
typedef struct {
    uint8_t    on;
    uint8_t    moving;      /* 1 = move burst, 0 = listening window */
    int8_t     dir;         /* +1 towards B, -1 towards A           */
    uint32_t   us;          /* current pulse width                  */
    uint32_t   steps;       /* steps done in this burst             */
    TickType_t phase_end;   /* end of the listening window          */
} sweep_t;

static void sweep_start(sweep_t *sw)
{
    sw->on = 1; g_sweeping = 1; sw->moving = 1; sw->dir = +1; sw->us = SERVO_US_A; sw->steps = 0;
    servo_set_us(sw->us);
    log_write("SEQ,state=start\r\n");
}

static void sweep_stop(sweep_t *sw, const char *why)
{
    sw->on = 0; g_sweeping = 0;
    servo_set_us(SERVO_US_OFF);                    /* let the servo go so it draws no holding current */
    g_blank_until = xTaskGetTickCount() + pdMS_TO_TICKS(SWEEP_SETTLE_MS);
    log_printf("SEQ,state=stop,reason=%s\r\n", why);
}

/* One servo step, called every SWEEP_TICK_MS while sweeping. */
static void sweep_tick(sweep_t *sw)
{
    TickType_t now = xTaskGetTickCount();

    if (sw->moving) {
        /* keep the EMG detector paused for the whole burst */
        g_blank_until = now + pdMS_TO_TICKS(SWEEP_TICK_MS + SWEEP_SETTLE_MS);
        int32_t next = (int32_t)sw->us + (int32_t)sw->dir * 50;
        if (next >= (int32_t)SERVO_US_B) { next = (int32_t)SERVO_US_B; sw->dir = -1; }
        if (next <= (int32_t)SERVO_US_A) { next = (int32_t)SERVO_US_A; sw->dir = +1; }
        sw->us = (uint32_t)next;
        servo_set_us(sw->us);
        if (++sw->steps >= SWEEP_BURST_STEPS) {
            sw->steps = 0;
            sw->moving = 0;
            sw->phase_end = now + pdMS_TO_TICKS(SWEEP_LISTEN_MS + SWEEP_SETTLE_MS);
        }
    } else if ((int32_t)(now - sw->phase_end) >= 0) {
        sw->moving = 1;
    }
}

static void ActuatorTask(void *arg)
{
    (void)arg;
    gesture_msg_t m;
    sweep_t sw = {0};

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    servo_set_us(SERVO_US_OFF);
    output_set(0);

    for (;;) {
        TickType_t wait = sw.on ? pdMS_TO_TICKS(SWEEP_TICK_MS) : portMAX_DELAY;
        BaseType_t got = xQueueReceive(qGesture, &m, wait);
        EventBits_t ev = xEventGroupGetBits(evSys);

        /* A fault, or leaving AUTO mode, stops the sweep. */
        if (sw.on && ((ev & EV_FAULT) || !(ev & EV_MODE_AUTO))) {
            sw.on = 0; g_sweeping = 0;
            servo_set_us(SERVO_US_OFF);
            log_write("SEQ,state=stop,reason=fault_or_mode\r\n");
        }
        if (got != pdTRUE) {
            if (sw.on) sweep_tick(&sw);
            continue;
        }
        if (ev & EV_FAULT) continue;

        uint32_t lat = (uint32_t)(xTaskGetTickCount() - m.t_onset) * portTICK_PERIOD_MS;

        if (m.type != G_ONSET) {
            static const char *const gname[] = { "ONSET", "SHORT", "LONG", "DOUBLE" };
            log_printf("GEST,type=%s,dur_ms=%lu,latency_ms=%lu,mode=%s\r\n", gname[m.type],
                       (unsigned long)m.dur_ms, (unsigned long)lat, mode_name(ev));
        }

        if ((ev & EV_MODE_MAN) && m.type == G_ONSET) {
            output_set(!g_output_on);
            log_printf("TEST,FR-MAN-01,out=%u,latency_ms=%lu\r\n",
                       (unsigned)g_output_on, (unsigned long)lat);
        } else if (ev & EV_MODE_AUTO) {
            if (m.type == G_SHORT) {
                output_set(!g_output_on);
                log_printf("TEST,FR-AUT-01,gesture=short,out=%u,latency_ms=%lu\r\n",
                           (unsigned)g_output_on, (unsigned long)lat);
            } else if (m.type == G_DOUBLE) {
                if (sw.on) sweep_stop(&sw, "double");
                servo_set_us(SERVO_US_OFF);
                output_set(0);              /* turn everything off directly */
                log_printf("TEST,FR-AUT-03,gesture=double,outputs_off=%u,latency_ms=%lu\r\n",
                           (unsigned)(g_output_on == 0u && g_servo_us == 0u), (unsigned long)lat);
            } else if (m.type == G_LONG) {
                if (!sw.on) {
                    log_printf("TEST,FR-AUT-02,gesture=long,sweep=start,latency_ms=%lu\r\n",
                               (unsigned long)lat);
                    sweep_start(&sw);
                } else {
                    log_printf("TEST,FR-AUT-04,gesture=long,sweep=stop,latency_ms=%lu\r\n",
                               (unsigned long)lat);
                    sweep_stop(&sw, "long_squeeze");
                }
            }
        }
        if (sw.on) sweep_tick(&sw);     /* keep the sweep moving after a gesture */
    }
}

/* ================= Safety task ================= */
static void SafetyTask(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, pdMS_TO_TICKS(100));
        EventBits_t ev = xEventGroupGetBits(evSys);
        uint8_t running = (ev & (EV_MODE_CAL | EV_MODE_MAN | EV_MODE_AUTO)) != 0u;

        if (bits & N_ESTOP) {
            enter_fault(F_ESTOP);
        } else if (running && (bits & N_SIG_FLAT)) {
            enter_fault(F_SIG_FLAT);
        } else if (running && (bits & N_SIG_SAT)) {
            enter_fault(F_SIG_SAT);
        } else if ((xTaskGetTickCount() - g_last_block_tick) > pdMS_TO_TICKS(ACQ_TIMEOUT_MS)) {
            enter_fault(F_ACQ_STALL);
        }
    }
}

/* ================= Supervisor task (UART commands) ================= */
static const char help_text[] =
    "\r\nEMG switch commands:\r\n"
    "  c = calibrate   m = manual   a = auto   i = idle\r\n"
    "  d = diagnostics r = reset fault   h = help\r\n";

static void SupervisorTask(void *arg)
{
    (void)arg;
    uint8_t c;

    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    log_write(help_text);

    for (;;) {
        if (xQueueReceive(qCmd, &c, portMAX_DELAY) != pdTRUE) continue;
        EventBits_t ev = xEventGroupGetBits(evSys);
        uint8_t faulted = (ev & EV_FAULT) != 0u;
        uint8_t calibrated = (ev & EV_CALIBRATED) != 0u;

        switch (c) {
        case 'c':
            if (faulted) { log_write("REJECT,cmd=c,reason=fault\r\n"); break; }
            set_mode(EV_MODE_CAL);
            log_write("MODE,CAL\r\n");
            break;
        case 'm':
        case 'a':
            if (faulted)     { log_printf("REJECT,cmd=%c,reason=fault\r\n", c); break; }
            if (!calibrated) { log_printf("REJECT,cmd=%c,reason=not_calibrated\r\n", c); break; }
            set_mode(c == 'm' ? EV_MODE_MAN : EV_MODE_AUTO);
            log_printf("MODE,%s\r\n", c == 'm' ? "MANUAL" : "AUTO");
            break;
        case 'i':
            set_mode(EV_MODE_IDLE);
            output_set(0);
            servo_set_us(SERVO_US_OFF);
            log_write("MODE,IDLE\r\n");
            break;
        case 'd':
            xTaskNotify(hDiag, N_DIAG_FULL, eSetBits);
            break;
        case 'r':
            if (!faulted) { log_write("REJECT,cmd=r,reason=no_fault\r\n"); break; }
            if (HAL_GPIO_ReadPin(B1_GPIO_Port, B1_Pin) == GPIO_PIN_RESET) {   /* B1 is active low */
                log_write("REJECT,cmd=r,reason=estop_still_pressed\r\n");
                break;
            }
            g_fault = F_NONE;
            g_lock = 0;
            xEventGroupClearBits(evSys, EV_FAULT);
            set_mode(EV_MODE_IDLE);
            xTimerChangePeriod(tmrHeartbeat, pdMS_TO_TICKS(500), 0);
            log_write("FAULT,cleared\r\n");
            break;
        case 'h':
        case '?':
            log_write(help_text);
            break;
        case '\r':
        case '\n':
            break;
        default:
            log_printf("INVALID,cmd=0x%02X\r\n", c);   /* no motion on invalid input */
            break;
        }
    }
}

/* ================= Diagnostics task ================= */
/* Run-time stats without using the heap.
 * vTaskGetRunTimeStats() allocates and frees memory, but heap_1 can't free,
 * which froze the board when 'd' was pressed. This version fills a static
 * array instead. */
#define DIAG_MAX_TASKS 12u
static TaskStatus_t diag_ts[DIAG_MAX_TASKS];

static void print_full_diag(void)
{
    uint32_t total = 0;
    UBaseType_t n = uxTaskGetSystemState(diag_ts, DIAG_MAX_TASKS, &total);
    uint32_t pct_div = total / 100u;
    if (pct_div == 0u) pct_div = 1u;

    log_write("DIAG,begin\r\n");
    for (UBaseType_t i = 0; i < n; i++) {
        log_printf("DIAG,task=%s,prio=%lu,cpu_pct=%lu,stack_free_words=%lu\r\n",
                   diag_ts[i].pcTaskName,
                   (unsigned long)diag_ts[i].uxCurrentPriority,
                   (unsigned long)(diag_ts[i].ulRunTimeCounter / pct_div),
                   (unsigned long)diag_ts[i].usStackHighWaterMark);
    }
    log_printf("DIAG,heap_free=%lu,ovr=%lu,drop=%lu\r\n",
               (unsigned long)xPortGetFreeHeapSize(),
               (unsigned long)g_overruns, (unsigned long)g_env_drops);
    log_write("DIAG,end\r\n");
}

static void DiagTask(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1000));

        EventBits_t ev = xEventGroupGetBits(evSys);
        log_printf("STAT,t=%lu,mode=%s,fault=%s,env=%lu,thr=%lu,out=%u,servo_us=%lu,ovr=%lu,drop=%lu\r\n",
                   (unsigned long)xTaskGetTickCount(), mode_name(ev), fault_names[g_fault],
                   (unsigned long)g_env, (unsigned long)g_thr, (unsigned)g_output_on,
                   (unsigned long)g_servo_us, (unsigned long)g_overruns,
                   (unsigned long)g_env_drops);

        uint32_t bits = 0;
        if (xTaskNotifyWait(0, 0xFFFFFFFFu, &bits, 0) == pdTRUE && (bits & N_DIAG_FULL))
            print_full_diag();
    }
}

/* ================= Software timer ================= */
static void HeartbeatCb(TimerHandle_t t)
{
    (void)t;
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
}

/* ================= Init ================= */
void App_Init(void)
{
    /* DWT cycle counter: times the e-stop ISR */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    mtxLog   = xSemaphoreCreateMutex();
    evSys    = xEventGroupCreate();
    qEnv     = xQueueCreate(8, sizeof(float));
    qGesture = xQueueCreate(4, sizeof(gesture_msg_t));
    qCmd     = xQueueCreate(16, sizeof(uint8_t));
    tmrHeartbeat = xTimerCreate("heartbeat", pdMS_TO_TICKS(500), pdTRUE, NULL, HeartbeatCb);
    configASSERT(mtxLog && evSys && qEnv && qGesture && qCmd && tmrHeartbeat);

    set_mode(EV_MODE_IDLE);
    g_lock = 0;
    g_fault = F_NONE;

    /* Stack sizes are in words. Priorities: higher number = more urgent. */
    configASSERT(xTaskCreate(SafetyTask,     "safety",     192, NULL, tskIDLE_PRIORITY + 6, &hSafety)     == pdPASS);
    configASSERT(xTaskCreate(FilterTask,     "filter",     256, NULL, tskIDLE_PRIORITY + 5, &hFilter)     == pdPASS);
    configASSERT(xTaskCreate(ClassifierTask, "classifier", 256, NULL, tskIDLE_PRIORITY + 4, &hClassifier) == pdPASS);
    configASSERT(xTaskCreate(ActuatorTask,   "actuator",   256, NULL, tskIDLE_PRIORITY + 3, &hActuator)   == pdPASS);
    configASSERT(xTaskCreate(SupervisorTask, "supervisor", 256, NULL, tskIDLE_PRIORITY + 2, &hSupervisor) == pdPASS);
    configASSERT(xTaskCreate(DiagTask,       "diag",       384, NULL, tskIDLE_PRIORITY + 1, &hDiag)       == pdPASS);

    xTimerStart(tmrHeartbeat, 0);
}

/* ================= ISR callbacks (HAL) ================= */
static void notify_from_isr(TaskHandle_t h, uint32_t bits)
{
    BaseType_t woken = pdFALSE;
    if (h != NULL) {
        xTaskNotifyFromISR(h, bits, eSetBits, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) notify_from_isr(hFilter, N_ADC_HALF);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) notify_from_isr(hFilter, N_ADC_FULL);
}

/* Emergency stop. Outputs are switched off right here in the interrupt;
 * logging and the mode change are left to the Safety task.
 * On the scope: button press to OUT_LED falling = stop latency,
 * PROBE pin high time = how long this ISR takes. */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin != B1_Pin) return;
    uint32_t c0 = DWT->CYCCNT;
    PROBE_GPIO_Port->BSRR = PROBE_Pin;                    /* probe high */
    g_lock = 1;
    outputs_off_raw();
    PROBE_GPIO_Port->BSRR = (uint32_t)PROBE_Pin << 16;    /* probe low  */
    g_estop_cycles = DWT->CYCCNT - c0;
    notify_from_isr(hSafety, N_ESTOP);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) return;
    BaseType_t woken = pdFALSE;
    if (qCmd != NULL) xQueueSendFromISR(qCmd, &rx_byte, &woken);
    HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) HAL_UART_Receive_IT(&huart2, &rx_byte, 1);
}

/* ================= FreeRTOS hooks ================= */
/* Run-time stats timer: TIM5, 32-bit, 10 kHz (rolls over after ~119 h). */
void configureTimerForRunTimeStats(void)
{
    HAL_TIM_Base_Start(&htim5);
}

unsigned long getRunTimeCounterValue(void)
{
    return (unsigned long)__HAL_TIM_GET_COUNTER(&htim5);
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    outputs_off_raw();
    for (;;) { }   /* stop here with outputs off; check pcTaskName in the debugger */
}
