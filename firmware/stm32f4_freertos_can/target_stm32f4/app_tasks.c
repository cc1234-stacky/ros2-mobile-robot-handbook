#include "app_tasks.h"
#include "bsp_stm32f4.h"
#include "can_protocol.h"
#include "pid.h"
#include "safety_fsm.h"
#include "stm32f407_regs.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

#include <stdio.h>

typedef struct {
    int16_t dist_mm;
    uint8_t ir_mask;
    uint16_t vbat_mv;
} SensorSnapshot;

static QueueHandle_t s_can_rx_queue = NULL;
static QueueHandle_t s_echo_us_queue = NULL;
static SemaphoreHandle_t s_state_mutex = NULL;
static SemaphoreHandle_t s_can_tx_mutex = NULL;

static TaskHandle_t s_h_sensor = NULL;
static TaskHandle_t s_h_control = NULL;
static TaskHandle_t s_h_can = NULL;
static TaskHandle_t s_h_diag = NULL;

static SmartCarSafetyFsm s_fsm;
static CanAliveTracker s_cmd_alive;
static SmartCarPid s_pid_left;
static SmartCarPid s_pid_right;
static SensorSnapshot s_latest_sensor = { -1, 0u, 7400u };
static CanWheelOdom s_latest_odom = { 0, 0, 0, 0 };
static uint8_t s_tx_alive = 0u;

/* Echo capture ISR state (TIM2 CH1) */
static volatile uint32_t s_echo_rise_us = 0u;
static volatile uint8_t s_echo_armed = 0u;

static bool app_can1_transmit(const BspCanFrame *frame) {
    bool ok = false;
    if (s_can_tx_mutex != NULL && xSemaphoreTake(s_can_tx_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        ok = bsp_can1_transmit(frame);
        xSemaphoreGive(s_can_tx_mutex);
    }
    return ok;
}

void CAN1_RX0_IRQHandler(void) {
    BaseType_t higher_woken = pdFALSE;
    BspCanFrame rx;

    while (bsp_can1_receive_fifo0(&rx)) {
        if (s_can_rx_queue != NULL) {
            (void)xQueueSendFromISR(s_can_rx_queue, &rx, &higher_woken);
        }
    }
    portYIELD_FROM_ISR(higher_woken);
}

void TIM2_IRQHandler(void) {
    BaseType_t higher_woken = pdFALSE;
    if ((TIM2->SR & (1UL << 1u)) != 0u) {
        uint32_t cap = TIM2->CCR1;
        TIM2->SR &= ~(1UL << 1u);
        if ((GPIOA->IDR & (1UL << 0u)) != 0u) {
            s_echo_rise_us = cap;
            s_echo_armed = 1u;
        } else if (s_echo_armed != 0u) {
            uint32_t pulse_us = cap - s_echo_rise_us;
            s_echo_armed = 0u;
            if (s_echo_us_queue != NULL) {
                (void)xQueueSendFromISR(s_echo_us_queue, &pulse_us, &higher_woken);
            }
        }
    }
    portYIELD_FROM_ISR(higher_woken);
}

static void task_sensor(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    (void)arg;

    for (;;) {
        uint32_t pulse_us = 0u;
        uint32_t stale_us = 0u;
        bool echo_received;
        int16_t dist_mm;
        uint8_t ir = bsp_ir_read_mask();
        uint16_t vbat = bsp_adc_read_vbat_mv();

        /* Drain stale captures and disarm edge state before issuing a fresh trigger. */
        while (xQueueReceive(s_echo_us_queue, &stale_us, 0) == pdPASS) {}
        s_echo_armed = 0u;

        bsp_ultrasonic_trigger();
        /* Wait up to 45 ms so HC-SR04 open-space no-echo pulse (~38 ms) completes and
         * maps to conservative 4000 mm rather than triggering a false sensor fault. */
        echo_received = (xQueueReceive(s_echo_us_queue, &pulse_us, pdMS_TO_TICKS(45)) == pdPASS);
        dist_mm = smartcar_ultrasonic_pulse_to_mm(pulse_us, echo_received);

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            s_latest_sensor.dist_mm = dist_mm;
            s_latest_sensor.ir_mask = ir;
            s_latest_sensor.vbat_mv = vbat;
            smartcar_safety_update_range(&s_fsm, dist_mm);
            smartcar_safety_update_vbat(&s_fsm, vbat);
            xSemaphoreGive(s_state_mutex);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(60)); /* ~16.7 Hz (>= 60 ms HC-SR04 cycle) */
    }
}

static void task_control(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    const float dt_s = 0.02f;
    const float ticks_to_mps = 0.001f; /* Placeholder scale; calibrate per encoder CPR */
    (void)arg;

    for (;;) {
        SmartCarSafetyOutput out;
        int16_t dl = bsp_encoder_read_left_delta();
        int16_t dr = bsp_encoder_read_right_delta();
        float meas_l = ((float)dl * ticks_to_mps) / dt_s;
        float meas_r = ((float)dr * ticks_to_mps) / dt_s;
        float pwm_l;
        float pwm_r;
        uint32_t now_ms = (uint32_t)xTaskGetTickCount();

        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            smartcar_safety_step(&s_fsm, now_ms, &out);
            if (out.left_mps == 0.0f && out.right_mps == 0.0f &&
                (out.state == FSM_ESTOP || out.state == FSM_WATCHDOG ||
                 out.state == FSM_UNDERVOLTAGE || out.state == FSM_CREEP ||
                 out.state == FSM_SENSOR_STOP)) {
                smartcar_pid_reset(&s_pid_left);
                smartcar_pid_reset(&s_pid_right);
            }
            pwm_l = smartcar_pid_update(&s_pid_left, out.left_mps, meas_l, dt_s);
            pwm_r = smartcar_pid_update(&s_pid_right, out.right_mps, meas_r, dt_s);
            s_latest_odom.left_mmps = (int16_t)(meas_l * 1000.0f);
            s_latest_odom.right_mmps = (int16_t)(meas_r * 1000.0f);
            s_latest_odom.pwm_l_permille = (int16_t)(pwm_l * 1000.0f);
            s_latest_odom.pwm_r_permille = (int16_t)(pwm_r * 1000.0f);
            xSemaphoreGive(s_state_mutex);

            bsp_motor_set_pwm(pwm_l, pwm_r);
        } else {
            /* Fail-safe: mutex contention timeout must not leave stale motor PWM latched. */
            smartcar_pid_reset(&s_pid_left);
            smartcar_pid_reset(&s_pid_right);
            bsp_motor_set_pwm(0.0f, 0.0f);
        }

        bsp_iwdg_kick();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20)); /* 50 Hz */
    }
}

static void task_can(void *arg) {
    TickType_t last_tx = xTaskGetTickCount();
    (void)arg;

    for (;;) {
        BspCanFrame rx;
        while (xQueueReceive(s_can_rx_queue, &rx, pdMS_TO_TICKS(5)) == pdPASS) {
            if (rx.std_id == SMARTCAR_CAN_ID_CMD_VEL) {
                CanCmdVel cmd;
                CanDecodeStatus st = smartcar_can_unpack_cmd_vel(rx.data, rx.dlc, &s_cmd_alive, &cmd);
                if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    if (st == CAN_DECODE_OK) {
                        smartcar_safety_set_alive_fault(&s_fsm, false);
                        smartcar_safety_set_command_with_flags(&s_fsm,
                                                               (float)cmd.linear_mmps / 1000.0f,
                                                               (float)cmd.angular_mradps / 1000.0f,
                                                               cmd.flags,
                                                               (uint32_t)xTaskGetTickCount());
                    } else if (st == CAN_DECODE_ERR_COUNTER) {
                        smartcar_safety_set_alive_fault(&s_fsm, true);
                    }
                    xSemaphoreGive(s_state_mutex);
                }
            }
        }

        if ((xTaskGetTickCount() - last_tx) >= pdMS_TO_TICKS(20)) {
            BspCanFrame tx_sens;
            BspCanFrame tx_odom;
            CanSensTelemetry sens;
            CanWheelOdom odom;

            last_tx = xTaskGetTickCount();
            if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                sens.dist_mm = s_latest_sensor.dist_mm;
                sens.ir_mask = s_latest_sensor.ir_mask;
                sens.fault_flags = s_fsm.fault_flags;
                sens.vbat_mv = s_latest_sensor.vbat_mv;
                sens.alive_counter = s_tx_alive;
                s_tx_alive = (uint8_t)((s_tx_alive + 1u) & 0x0Fu);
                odom = s_latest_odom;
                xSemaphoreGive(s_state_mutex);

                tx_sens.std_id = SMARTCAR_CAN_ID_SENS_TELEMETRY;
                tx_sens.dlc = SMARTCAR_CAN_DLC;
                smartcar_can_pack_sens_telemetry(&sens, tx_sens.data);
                (void)app_can1_transmit(&tx_sens);

                tx_odom.std_id = SMARTCAR_CAN_ID_WHEEL_ODOM;
                tx_odom.dlc = SMARTCAR_CAN_DLC;
                smartcar_can_pack_wheel_odom(&odom, tx_odom.data);
                (void)app_can1_transmit(&tx_odom);
            }
        }
    }
}

static void task_diag(void *arg) {
    TickType_t last_wake = xTaskGetTickCount();
    (void)arg;

    for (;;) {
        BspCanFrame tx_diag;
        CanDiagHeartbeat hb;
        UBaseType_t min_words = 255u;
        uint8_t tec = 0u;
        uint8_t rec = 0u;
        char uart_buf[64];
        int16_t dist_mm = -1;
        uint8_t ir_mask = 0u;
        uint8_t fsm_state = 0u;

        if (s_h_sensor != NULL) {
            UBaseType_t w = uxTaskGetStackHighWaterMark(s_h_sensor);
            if (w < min_words) { min_words = w; }
        }
        if (s_h_control != NULL) {
            UBaseType_t w = uxTaskGetStackHighWaterMark(s_h_control);
            if (w < min_words) { min_words = w; }
        }
        if (s_h_can != NULL) {
            UBaseType_t w = uxTaskGetStackHighWaterMark(s_h_can);
            if (w < min_words) { min_words = w; }
        }

        bsp_can1_get_error_counters(&tec, &rec);
        if (xSemaphoreTake(s_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            fsm_state = (uint8_t)s_fsm.state;
            dist_mm = s_latest_sensor.dist_mm;
            ir_mask = s_latest_sensor.ir_mask;
            xSemaphoreGive(s_state_mutex);
        }

        hb.fsm_state = fsm_state;
        hb.can_tec = tec;
        hb.can_rec = rec;
        hb.min_stack_words = (uint8_t)((min_words > 255u) ? 255u : min_words);
        hb.free_heap_kb = (uint16_t)(xPortGetFreeHeapSize() / 1024u);
        hb.uptime_s = (uint16_t)(xTaskGetTickCount() / 1000u);

        tx_diag.std_id = SMARTCAR_CAN_ID_DIAG_HEARTBEAT;
        tx_diag.dlc = SMARTCAR_CAN_DLC;
        smartcar_can_pack_diag_heartbeat(&hb, tx_diag.data);
        (void)app_can1_transmit(&tx_diag);

        (void)snprintf(uart_buf, sizeof(uart_buf), "$DIAG,%u,%d,%u,%u,%u\r\n",
                       (unsigned)hb.fsm_state, (int)dist_mm, (unsigned)ir_mask,
                       (unsigned)hb.min_stack_words, (unsigned)hb.free_heap_kb);
        bsp_uart2_send_str(uart_buf);

        GPIOD->ODR ^= (1UL << 12u); /* Toggle heartbeat LED */
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500)); /* 2 Hz */
    }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    (void)pcTaskName;
    bsp_motor_set_pwm(0.0f, 0.0f);
    for (;;) {}
}

void vApplicationMallocFailedHook(void) {
    bsp_motor_set_pwm(0.0f, 0.0f);
    for (;;) {}
}

void app_tasks_create_and_start(void) {
    smartcar_safety_init(&s_fsm, 0u);
    smartcar_alive_init(&s_cmd_alive);
    smartcar_pid_init(&s_pid_left, 1.4f, 0.8f, 0.02f, 0.5f, -1.0f, 1.0f, 0.25f);
    smartcar_pid_init(&s_pid_right, 1.4f, 0.8f, 0.02f, 0.5f, -1.0f, 1.0f, 0.25f);

    s_can_rx_queue = xQueueCreate(16, sizeof(BspCanFrame));
    s_echo_us_queue = xQueueCreate(4, sizeof(uint32_t));
    s_state_mutex = xSemaphoreCreateMutex();
    s_can_tx_mutex = xSemaphoreCreateMutex();

    configASSERT(s_can_rx_queue != NULL);
    configASSERT(s_echo_us_queue != NULL);
    configASSERT(s_state_mutex != NULL);
    configASSERT(s_can_tx_mutex != NULL);

    (void)xTaskCreate(task_control, "Control", 384, NULL, 5, &s_h_control);
    (void)xTaskCreate(task_can,     "CAN",     384, NULL, 4, &s_h_can);
    (void)xTaskCreate(task_sensor,  "Sensor",  256, NULL, 3, &s_h_sensor);
    (void)xTaskCreate(task_diag,    "Diag",    384, NULL, 1, &s_h_diag);

    vTaskStartScheduler();
}
