#ifndef BSP_STM32F4_H
#define BSP_STM32F4_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t std_id;
    uint8_t dlc;
    uint8_t data[8];
} BspCanFrame;

void bsp_clock_init_168mhz(void);
void bsp_gpio_init(void);
void bsp_motor_pwm_init(void);
void bsp_motor_set_pwm(float left_norm, float right_norm);
void bsp_encoders_init(void);
int16_t bsp_encoder_read_left_delta(void);
int16_t bsp_encoder_read_right_delta(void);
void bsp_ultrasonic_init(void);
void bsp_ultrasonic_trigger(void);
uint8_t bsp_ir_read_mask(void);
void bsp_adc_vbat_init(void);
uint16_t bsp_adc_read_vbat_mv(void);
void bsp_can1_init_500kbps(void);
bool bsp_can1_transmit(const BspCanFrame *frame);
bool bsp_can1_receive_fifo0(BspCanFrame *frame);
void bsp_can1_get_error_counters(uint8_t *tec, uint8_t *rec);
void bsp_uart2_init_115200(void);
void bsp_uart2_send_str(const char *s);
void bsp_iwdg_init(void);
void bsp_iwdg_kick(void);

#endif /* BSP_STM32F4_H */
