#include "app_tasks.h"
#include "bsp_stm32f4.h"

int main(void) {
    bsp_clock_init_168mhz();
    bsp_gpio_init();
    bsp_motor_pwm_init();
    bsp_encoders_init();
    bsp_ultrasonic_init();
    bsp_adc_vbat_init();
    bsp_can1_init_500kbps();
    bsp_uart2_init_115200();
    bsp_iwdg_init();

    app_tasks_create_and_start();

    for (;;) {}
}
