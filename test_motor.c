#include "stm32f103xb.h"
#include <stdint.h>

#define SYSCLK_HZ 8000000U
#define PWM_FREQ 10000U
#define PWM_PERIOD (SYSCLK_HZ / PWM_FREQ)

#define DUTY 70U
#define TEST_MOTOR 1U

static volatile uint32_t ms_ticks = 0;

/* Configure SysTick for 1 ms */
static void SysTick_Init(void)
{
    SysTick->LOAD = SYSCLK_HZ / 1000U - 1U;
    SysTick->VAL = 0;

    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

void SysTick_Handler(void)
{
    ms_ticks++;
}

static void Delay_ms(uint32_t ms)
{
    uint32_t start = ms_ticks;

    while ((uint32_t)(ms_ticks - start) < ms)
    {
    }
}

/* Configure GPIO for TB6612FNG */
static void GPIO_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN |
                    RCC_APB2ENR_IOPBEN;

    (void)RCC->APB2ENR;

    // Set AIN1, AIN2 and STBY LOW initially
    GPIOB->BRR = (1U << 12) |
                 (1U << 13) |
                 (1U << 14);

    // PA8: Alternate Function Push-Pull, 50 MHz
    GPIOA->CRH &= ~(0xFU << 0);
    GPIOA->CRH |= (0xBU << 0);

    // PB12, PB13, PB14: GPIO Output Push-Pull
    GPIOB->CRH &= ~((0xFU << 16) |
                    (0xFU << 20) |
                    (0xFU << 24));

    GPIOB->CRH |= ((0x2U << 16) |
                   (0x2U << 20) |
                   (0x2U << 24));
}

/* Configure TIM1_CH1 for PWM at 10 kHz */
static void PWM_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    (void)RCC->APB2ENR;

    // Enable ARR preload
    TIM1->CR1 = TIM_CR1_ARPE;

    TIM1->PSC = 0;
    TIM1->ARR = PWM_PERIOD - 1U;
    TIM1->CCR1 = 0;

    // PWM mode 1 and CCR1 preload
    TIM1->CCMR1 = (6U << 4) |
                  TIM_CCMR1_OC1PE;

    // Enable channel 1 output
    TIM1->CCER = TIM_CCER_CC1E;

    // Enable main output (required for TIM1)
    TIM1->BDTR = TIM_BDTR_MOE;

    // Load PSC, ARR and CCR1
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;

    // Start timer
    TIM1->CR1 |= TIM_CR1_CEN;
}

/* Set PWM duty cycle in percent */
static void PWM_SetDuty(uint32_t duty)
{
    if (duty > 100U)
        duty = 100U;

    TIM1->CCR1 = PWM_PERIOD * duty / 100U;
}

/* Set motor direction */
static void Motor_Forward(void)
{
    // AIN1 = 1, AIN2 = 0
    GPIOB->BSRR = (1U << 12) |
                  (1U << (13 + 16));
}

/* Disable motor driver */
static void Motor_Stop(void)
{
    GPIOB->BRR = (1U << 14); // STBY = 0
    PWM_SetDuty(0);
}

int main(void)
{
    SysTick_Init();
    GPIO_Init();
    PWM_Init();

    Motor_Forward();
    PWM_SetDuty(DUTY);

    if (TEST_MOTOR)
    {
        Delay_ms(2000);

        // Enable TB6612FNG
        GPIOB->BSRR = (1U << 14);

        // Run motor for 1 second
        Delay_ms(1000);

        Motor_Stop();
    }

    while (1)
    {
    }
}