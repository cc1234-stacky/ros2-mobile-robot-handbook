#include "bsp_stm32f4.h"
#include "can_protocol.h"
#include "stm32f407_regs.h"

#include <stddef.h>

uint32_t SystemCoreClock = 168000000UL;

static uint16_t s_prev_enc_l = 0u;
static uint16_t s_prev_enc_r = 0u;
static uint32_t s_adc_vdda_mv = 3300UL;

#define BSP_ADC_EOC_TIMEOUT_LOOPS   100000UL
#define BSP_CLOCK_TIMEOUT_LOOPS     1000000UL
#define BSP_CAN_INIT_TIMEOUT_LOOPS  200000UL
#define BSP_IWDG_SR_TIMEOUT_LOOPS   200000UL

static bool adc1_sample_channel_raw(uint32_t channel, uint16_t *out_raw) {
    uint32_t timeout = BSP_ADC_EOC_TIMEOUT_LOOPS;

    ADC1->SQR3 = (channel & 0x1FUL);
    ADC1->SR &= ~(1UL << 1u); /* Clear stale EOC */
    ADC1->CR2 |= (1UL << 30u); /* SWSTART */
    while ((ADC1->SR & (1UL << 1u)) == 0u) {
        if (--timeout == 0u) {
            return false;
        }
    }
    if (out_raw != NULL) {
        *out_raw = (uint16_t)(ADC1->DR & 0x0FFFu);
    } else {
        (void)ADC1->DR;
    }
    return true;
}

static void gpio_set_mode(GPIO_TypeDef *gpio, uint32_t pin, uint32_t mode) {
    gpio->MODER &= ~(3UL << (pin * 2u));
    gpio->MODER |= ((mode & 3UL) << (pin * 2u));
}

static void gpio_set_af(GPIO_TypeDef *gpio, uint32_t pin, uint32_t af) {
    uint32_t idx = pin >> 3u;
    uint32_t shift = (pin & 7u) * 4u;
    gpio->AFR[idx] &= ~(0xFUL << shift);
    gpio->AFR[idx] |= ((af & 0xFUL) << shift);
}

void bsp_clock_init_168mhz(void) {
    uint32_t timeout;
    bool hse_ok = true;

    /* Enable FPU CP10/CP11 full access */
    SCB_CPACR |= (0xFUL << 20u);

    /* Enable HSE (8 MHz external crystal assumed on Discovery/carrier V2.0) with bounded timeout */
    RCC->CR |= (1UL << 16u);
    timeout = BSP_CLOCK_TIMEOUT_LOOPS;
    while ((RCC->CR & (1UL << 17u)) == 0u) {
        if (--timeout == 0u) {
            hse_ok = false;
            RCC->CR &= ~(1UL << 16u); /* Disable failed HSE and fall back to internal 16 MHz HSI */
            break;
        }
    }

    /* Enable PWR clock and Voltage Regulator Scale 1 */
    RCC->APB1ENR |= (1UL << 28u);
    PWR->CR |= (1UL << 14u);

    /* Flash 5 wait states + prefetch + I/D cache for 168 MHz */
    FLASH->ACR = (5UL << 0u) | (1UL << 8u) | (1UL << 9u) | (1UL << 10u);

    /* PLL -> 168 MHz SYSCLK, 48 MHz PLLQ:
     *   HSE=8 MHz:  PLLM=8,  PLLN=336, PLLP=2 (/2), PLLSRC=1 (HSE)
     *   HSI=16 MHz: PLLM=16, PLLN=336, PLLP=2 (/2), PLLSRC=0 (HSI fallback) */
    if (hse_ok) {
        RCC->PLLCFGR = (8UL << 0u) | (336UL << 6u) | (0UL << 16u) | (1UL << 22u) | (7UL << 24u);
    } else {
        RCC->PLLCFGR = (16UL << 0u) | (336UL << 6u) | (0UL << 16u) | (0UL << 22u) | (7UL << 24u);
    }

    /* AHB=168 MHz (/1), APB1=42 MHz (/4), APB2=84 MHz (/2) */
    RCC->CFGR = (0UL << 4u) | (5UL << 10u) | (4UL << 13u);

    RCC->CR |= (1UL << 24u); /* PLLON */
    timeout = BSP_CLOCK_TIMEOUT_LOOPS;
    while ((RCC->CR & (1UL << 25u)) == 0u) {
        if (--timeout == 0u) {
            /* Fail-safe: stay on 16 MHz HSI rather than spinning forever */
            RCC->CR &= ~(1UL << 24u);
            RCC->CFGR = 0u;
            SystemCoreClock = 16000000UL;
            return;
        }
    }

    RCC->CFGR = (RCC->CFGR & ~3UL) | 2UL; /* SW = PLL */
    timeout = BSP_CLOCK_TIMEOUT_LOOPS;
    while ((RCC->CFGR & (3UL << 2u)) != (2UL << 2u)) {
        if (--timeout == 0u) {
            RCC->CFGR &= ~3UL; /* Revert SW to HSI */
            SystemCoreClock = 16000000UL;
            return;
        }
    }

    SystemCoreClock = 168000000UL;
}

void bsp_gpio_init(void) {
    RCC->AHB1ENR |= (1UL << 0u) | (1UL << 1u) | (1UL << 2u) | (1UL << 3u);

    /* 4-ch IR array on PC0..PC3 (inputs with pull-up) */
    for (uint32_t pin = 0u; pin < 4u; ++pin) {
        gpio_set_mode(GPIOC, pin, 0u);
        GPIOC->PUPDR &= ~(3UL << (pin * 2u));
        GPIOC->PUPDR |= (1UL << (pin * 2u));
    }

    /* Motor direction pins (TB6612FNG): PD0/PD1 (L), PD2/PD3 (R) */
    for (uint32_t pin = 0u; pin < 4u; ++pin) {
        gpio_set_mode(GPIOD, pin, 1u);
        GPIOD->BSRR = (1UL << (pin + 16u));
    }

    /* Ultrasonic TRIG on PA1 (output), Status LED on PD12 (output) */
    gpio_set_mode(GPIOA, 1u, 1u);
    gpio_set_mode(GPIOD, 12u, 1u);
}

void bsp_motor_pwm_init(void) {
    /* TIM1 CH1 (PA8) & CH2 (PA9) @ 20 kHz PWM (APB2 timer clock = 168 MHz) */
    RCC->APB2ENR |= (1UL << 0u);
    gpio_set_mode(GPIOA, 8u, 2u);
    gpio_set_mode(GPIOA, 9u, 2u);
    gpio_set_af(GPIOA, 8u, 1u);
    gpio_set_af(GPIOA, 9u, 1u);

    TIM1->PSC = 0u;
    TIM1->ARR = 8399u; /* 168 MHz / 8400 = 20 kHz */
    TIM1->CCMR1 = (6UL << 4u) | (1UL << 3u) | (6UL << 12u) | (1UL << 11u);
    TIM1->CCER = (1UL << 0u) | (1UL << 4u);
    TIM1->BDTR = (1UL << 15u); /* MOE */
    TIM1->CCR1 = 0u;
    TIM1->CCR2 = 0u;
    TIM1->EGR = 1u;  /* UG=1: latch PSC/ARR/CCR shadow registers before CEN */
    TIM1->SR = 0u;
    TIM1->CR1 = (1UL << 7u) | (1UL << 0u); /* ARPE + CEN */
}

void bsp_motor_set_pwm(float left_norm, float right_norm) {
    float l = (left_norm > 1.0f) ? 1.0f : ((left_norm < -1.0f) ? -1.0f : left_norm);
    float r = (right_norm > 1.0f) ? 1.0f : ((right_norm < -1.0f) ? -1.0f : right_norm);
    uint32_t duty_l = (uint32_t)(((l < 0.0f) ? -l : l) * 8399.0f);
    uint32_t duty_r = (uint32_t)(((r < 0.0f) ? -r : r) * 8399.0f);

    if (l > 0.02f) {
        GPIOD->BSRR = (1UL << 0u) | (1UL << 17u);
    } else if (l < -0.02f) {
        GPIOD->BSRR = (1UL << 16u) | (1UL << 1u);
    } else {
        GPIOD->BSRR = (1UL << 16u) | (1UL << 17u);
        duty_l = 0u;
    }

    if (r > 0.02f) {
        GPIOD->BSRR = (1UL << 2u) | (1UL << 19u);
    } else if (r < -0.02f) {
        GPIOD->BSRR = (1UL << 18u) | (1UL << 3u);
    } else {
        GPIOD->BSRR = (1UL << 18u) | (1UL << 19u);
        duty_r = 0u;
    }

    TIM1->CCR1 = duty_l;
    TIM1->CCR2 = duty_r;
}

void bsp_encoders_init(void) {
    /* TIM3 (PA6/PA7 AF2) = left wheel, TIM4 (PB6/PB7 AF2) = right wheel */
    RCC->APB1ENR |= (1UL << 1u) | (1UL << 2u);
    gpio_set_mode(GPIOA, 6u, 2u);
    gpio_set_mode(GPIOA, 7u, 2u);
    gpio_set_af(GPIOA, 6u, 2u);
    gpio_set_af(GPIOA, 7u, 2u);

    gpio_set_mode(GPIOB, 6u, 2u);
    gpio_set_mode(GPIOB, 7u, 2u);
    gpio_set_af(GPIOB, 6u, 2u);
    gpio_set_af(GPIOB, 7u, 2u);

    TIM3->PSC = 0u;
    TIM3->ARR = 0xFFFFu;
    TIM3->CCMR1 = (1UL << 0u) | (1UL << 8u); /* CC1S=01 (TI1), CC2S=01 (TI2) */
    TIM3->CCER = 0u;                         /* Non-inverted rising polarity */
    TIM3->SMCR = 3u;                         /* Encoder mode 3 (both edges) */
    TIM3->CNT = 0u;
    TIM3->EGR = 1u;                          /* UG=1: latch shadow registers before CEN */
    TIM3->SR = 0u;
    TIM3->CR1 = 1u;
    s_prev_enc_l = (uint16_t)TIM3->CNT;

    TIM4->PSC = 0u;
    TIM4->ARR = 0xFFFFu;
    TIM4->CCMR1 = (1UL << 0u) | (1UL << 8u); /* CC1S=01 (TI1), CC2S=01 (TI2) */
    TIM4->CCER = 0u;
    TIM4->SMCR = 3u;
    TIM4->CNT = 0u;
    TIM4->EGR = 1u;                          /* UG=1: latch shadow registers before CEN */
    TIM4->SR = 0u;
    TIM4->CR1 = 1u;
    s_prev_enc_r = (uint16_t)TIM4->CNT;
}

int16_t bsp_encoder_read_left_delta(void) {
    uint16_t now = (uint16_t)TIM3->CNT;
    int16_t delta = (int16_t)(now - s_prev_enc_l);
    s_prev_enc_l = now;
    return delta;
}

int16_t bsp_encoder_read_right_delta(void) {
    uint16_t now = (uint16_t)TIM4->CNT;
    int16_t delta = (int16_t)(now - s_prev_enc_r);
    s_prev_enc_r = now;
    return delta;
}

void bsp_ultrasonic_init(void) {
    /* TIM2 CH1 (PA0 AF1) @ 1 MHz tick for non-blocking HC-SR04 echo capture */
    RCC->APB1ENR |= (1UL << 0u);
    gpio_set_mode(GPIOA, 0u, 2u);
    gpio_set_af(GPIOA, 0u, 1u);

    TIM2->PSC = 83u;       /* APB1 timer clock 84 MHz / 84 = 1 MHz (1 us) */
    TIM2->ARR = 0xFFFFFFFFUL;
    TIM2->CNT = 0u;
    TIM2->EGR = 1u;        /* UG=1: load PSC/ARR shadow registers immediately */
    TIM2->SR = 0u;         /* Clear UIF set by UG before enabling capture IRQ */
    TIM2->CCMR1 = 1u;      /* CC1S = TI1 */
    TIM2->CCER = (1UL << 0u) | (1UL << 1u) | (1UL << 3u); /* Both edges */
    TIM2->DIER = (1UL << 1u); /* CC1IE */
    TIM2->CR1 = 1u;

    nvic_set_priority(TIM2_IRQn, 6u);
    nvic_enable_irq(TIM2_IRQn);
}

void bsp_ultrasonic_trigger(void) {
    /* Short 12 us trigger pulse on PA1 (~2016 cycles @ 168 MHz) */
    GPIOA->BSRR = (1UL << 1u);
    for (volatile uint32_t i = 0u; i < 400u; ++i) {
        __asm volatile("nop");
    }
    GPIOA->BSRR = (1UL << 17u);
}

uint8_t bsp_ir_read_mask(void) {
    return (uint8_t)(GPIOC->IDR & 0x0Fu);
}

void bsp_adc_vbat_init(void) {
    uint16_t vref_raw = 0u;
    uint16_t vref_cal;

    /* ADC1 IN4 (PA4) monitoring 2S battery via 1:3 resistor divider */
    RCC->APB2ENR |= (1UL << 8u);
    gpio_set_mode(GPIOA, 4u, 3u); /* Analog */

    /* APB2 = 84 MHz -> ADCPRE = /4 (bits 17:16 = 0b01) => f_ADC = 21 MHz (<= 36 MHz spec).
     * Enable TSVREFE (bit 23) for internal VREFINT software VDDA calibration. */
    ADC_COMMON->CCR = (ADC_COMMON->CCR & ~(3UL << 16u)) | (1UL << 16u) | (1UL << 23u);

    /* Sample times: ch4 = 84 cycles (~4 us), ch17 (VREFINT) = 480 cycles (~22.8 us >= 10 us spec) */
    ADC1->SMPR2 = (4UL << 12u);
    ADC1->SMPR1 = (7UL << 21u);
    ADC1->SQR1 = 0u;            /* 1 conversion in regular sequence */
    ADC1->SQR3 = 4u;
    ADC1->CR2 = (1UL << 0u);    /* ADON */

    /* STM32F407 ADC has no CR2.CAL bit (factory-calibrated silicon); wait t_STAB (~5 us)
     * and run a discard warm-up conversion + VREFINT_CAL VDDA reference calibration. */
    for (volatile uint32_t i = 0u; i < 400u; ++i) {
        __asm volatile("nop");
    }
    (void)adc1_sample_channel_raw(4u, NULL); /* Discard first warm-up sample */

    s_adc_vdda_mv = 3300UL;
    vref_cal = *VREFINT_CAL_ADDR;
    if (vref_cal >= 1000u && vref_cal <= 2500u && adc1_sample_channel_raw(17u, &vref_raw) && vref_raw > 0u) {
        uint32_t cal_vdda = (3300UL * (uint32_t)vref_cal) / (uint32_t)vref_raw;
        if (cal_vdda >= 2700UL && cal_vdda <= 3600UL) {
            s_adc_vdda_mv = cal_vdda;
        }
    }
    ADC1->SQR3 = 4u;
}

uint16_t bsp_adc_read_vbat_mv(void) {
    uint16_t raw = 0u;
    if (!adc1_sample_channel_raw(4u, &raw)) {
        /* EOC timeout fail-safe: report 0 mV so safety FSM latches undervoltage stop */
        return 0u;
    }
    /* Calibrated Vdda (nominal 3300 mV), divider=3.0 => Vbat = raw * (3 * Vdda) / 4095 */
    return (uint16_t)(((uint32_t)raw * (s_adc_vdda_mv * 3UL)) / 4095UL);
}

void bsp_can1_init_500kbps(void) {
    /* bxCAN1 on PD0/PD1? On STM32F407 LQFP100, use PB8 (RX) / PB9 (TX) AF9 to avoid PD0/PD1 motor pins */
    RCC->APB1ENR |= (1UL << 25u);
    gpio_set_mode(GPIOB, 8u, 2u);
    gpio_set_mode(GPIOB, 9u, 2u);
    gpio_set_af(GPIOB, 8u, 9u);
    gpio_set_af(GPIOB, 9u, 9u);

    uint32_t timeout;

    CAN1->MCR |= (1UL << 0u); /* INRQ */
    timeout = BSP_CAN_INIT_TIMEOUT_LOOPS;
    while ((CAN1->MSR & (1UL << 0u)) == 0u) {
        if (--timeout == 0u) {
            return;
        }
    }
    CAN1->MCR &= ~(1UL << 1u); /* Exit SLEEP */
    CAN1->MCR |= (1UL << 6u);  /* ABOM: Automatic bus-off recovery */

    /* Bit timing for APB1 = 42 MHz -> 500 kbps:
     * BRP = 6 (reg 5) -> tq = 6 / 42 MHz = 142.86 ns
     * Sync(1) + TS1(11, reg 10) + TS2(2, reg 1) = 14 tq => 42e6 / (6 * 14) = 500,000 bps
     * Sample point = (1 + 11) / 14 = 85.7%
     */
    CAN1->BTR = (0UL << 24u) | (1UL << 20u) | (10UL << 16u) | (5UL << 0u);

    /* Filter bank 0: accept only standard ID 0x101 data frames (IDE=0, RTR=0) into FIFO0 */
    CAN1->FMR |= (1UL << 0u); /* FINIT */
    CAN1->FA1R &= ~(1UL << 0u);
    CAN1->FM1R &= ~(1UL << 0u); /* Mask mode */
    CAN1->FS1R |= (1UL << 0u);  /* 32-bit scale */
    CAN1->FFA1R &= ~(1UL << 0u); /* Assign to FIFO0 */
    CAN1->sFilterRegister[0].FR1 = (SMARTCAR_CAN_ID_CMD_VEL << 21u);
    CAN1->sFilterRegister[0].FR2 = (0x7FFUL << 21u) | (1UL << 2u) | (1UL << 1u); /* Exact StdID + IDE=0 + RTR=0 */
    CAN1->FA1R |= (1UL << 0u);
    CAN1->FMR &= ~(1UL << 0u);

    CAN1->IER |= (1UL << 1u); /* FMPIE0 */
    nvic_set_priority(CAN1_RX0_IRQn, 5u);
    nvic_enable_irq(CAN1_RX0_IRQn);

    CAN1->MCR &= ~(1UL << 0u); /* Leave init mode */
    timeout = BSP_CAN_INIT_TIMEOUT_LOOPS;
    while ((CAN1->MSR & (1UL << 0u)) != 0u) {
        if (--timeout == 0u) {
            return;
        }
    }
}

bool bsp_can1_transmit(const BspCanFrame *frame) {
    uint32_t mbx;
    uint32_t dl = 0u;
    uint32_t dh = 0u;
    uint32_t primask;

    if (frame == NULL || frame->dlc > 8u) {
        return false;
    }
    for (uint8_t i = 0u; i < 4u; ++i) {
        dl |= ((uint32_t)frame->data[i] << (i * 8u));
        dh |= ((uint32_t)frame->data[i + 4u] << (i * 8u));
    }

    /* Protect TX mailbox allocation + register programming against concurrent callers */
    __asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask) :: "memory");
    if ((CAN1->TSR & (1UL << 26u)) != 0u) {
        mbx = 0u;
    } else if ((CAN1->TSR & (1UL << 27u)) != 0u) {
        mbx = 1u;
    } else if ((CAN1->TSR & (1UL << 28u)) != 0u) {
        mbx = 2u;
    } else {
        __asm volatile("msr primask, %0" :: "r"(primask) : "memory");
        return false;
    }

    CAN1->sTxMailBox[mbx].TDTR = frame->dlc;
    CAN1->sTxMailBox[mbx].TDLR = dl;
    CAN1->sTxMailBox[mbx].TDHR = dh;
    CAN1->sTxMailBox[mbx].TIR = ((frame->std_id & 0x7FFUL) << 21u) | 1UL; /* TXRQ */
    __asm volatile("msr primask, %0" :: "r"(primask) : "memory");
    return true;
}

bool bsp_can1_receive_fifo0(BspCanFrame *frame) {
    uint32_t dl;
    uint32_t dh;

    if (frame == NULL || (CAN1->RF0R & 0x03u) == 0u) {
        return false;
    }
    frame->std_id = (CAN1->sFIFOMailBox[0].RIR >> 21u) & 0x7FFUL;
    frame->dlc = (uint8_t)(CAN1->sFIFOMailBox[0].RDTR & 0x0Fu);
    dl = CAN1->sFIFOMailBox[0].RDLR;
    dh = CAN1->sFIFOMailBox[0].RDHR;
    for (uint8_t i = 0u; i < 4u; ++i) {
        frame->data[i] = (uint8_t)((dl >> (i * 8u)) & 0xFFu);
        frame->data[i + 4u] = (uint8_t)((dh >> (i * 8u)) & 0xFFu);
    }
    CAN1->RF0R |= (1UL << 5u); /* RFOM0 release */
    return true;
}

void bsp_can1_get_error_counters(uint8_t *tec, uint8_t *rec) {
    uint32_t esr = CAN1->ESR;
    if (tec != NULL) {
        *tec = (uint8_t)((esr >> 16u) & 0xFFu);
    }
    if (rec != NULL) {
        *rec = (uint8_t)((esr >> 24u) & 0xFFu);
    }
}

void bsp_uart2_init_115200(void) {
    /* USART2 TX=PA2, RX=PA3 (AF7), APB1 = 42 MHz -> BRR = 42e6 / 115200 = 364.58 (~0x016D) */
    RCC->APB1ENR |= (1UL << 17u);
    gpio_set_mode(GPIOA, 2u, 2u);
    gpio_set_mode(GPIOA, 3u, 2u);
    gpio_set_af(GPIOA, 2u, 7u);
    gpio_set_af(GPIOA, 3u, 7u);

    USART2->BRR = 0x016Du;
    USART2->CR1 = (1UL << 13u) | (1UL << 3u) | (1UL << 2u); /* UE | TE | RE */
}

void bsp_uart2_send_str(const char *s) {
    if (s == NULL) {
        return;
    }
    while (*s != '\0') {
        while ((USART2->SR & (1UL << 7u)) == 0u) {}
        USART2->DR = (uint8_t)(*s++);
    }
}

void bsp_iwdg_init(void) {
    uint32_t timeout;

    /* ~500 ms hardware watchdog: LSI ~32 kHz / 32 = 1 kHz, reload = 500 (RM0090 §21.3.2) */
    IWDG->KR = 0xCCCCu; /* Enable IWDG & LSI */
    IWDG->KR = 0x5555u; /* Unlock PR/RLR */

    timeout = BSP_IWDG_SR_TIMEOUT_LOOPS;
    while ((IWDG->SR & (1UL << 0u)) != 0u && --timeout > 0u) {} /* Wait PVU == 0 */
    IWDG->PR = 3u;

    timeout = BSP_IWDG_SR_TIMEOUT_LOOPS;
    while ((IWDG->SR & (1UL << 1u)) != 0u && --timeout > 0u) {} /* Wait RVU == 0 */
    IWDG->RLR = 500u;

    timeout = BSP_IWDG_SR_TIMEOUT_LOOPS;
    while ((IWDG->SR & 0x03UL) != 0u && --timeout > 0u) {} /* Wait PVU & RVU sync */
    IWDG->KR = 0xAAAAu; /* Reload with updated RLR */
}

void bsp_iwdg_kick(void) {
    IWDG->KR = 0xAAAAu;
}
