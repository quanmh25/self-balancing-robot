#include "stm32f446xx.h"

static void Peripherals_Init(void) {
    // Enable clocks for GPIOA and TIM6
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;

    (void)RCC->AHB1ENR;
    (void)RCC->APB1ENR;

    // Configure PA5 as output (LED2)
    GPIOA->MODER &= ~(3U << 10);
    GPIOA->MODER |=  (1U << 10);

    // Turn off LED2 initially
    GPIOA->ODR &= ~(1U << 5);

    // Configure TIM6 to generate an interrupt every 2 seconds
    // TIM6 clock = 16 MHz
    TIM6->PSC = 15999;  // 16 MHz / 16000 = 1 kHz
    TIM6->ARR = 599;   // 1 kHz / 100 = 10 Hz

    // Load prescaler and clear update flag
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;

    // Enable TIM6 update interrupt
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_EnableIRQ(TIM6_DAC_IRQn);

    // Start TIM6
    TIM6->CR1 |= TIM_CR1_CEN;
}

void TIM6_DAC_IRQHandler(void) {
    if (TIM6->SR & TIM_SR_UIF) {
        // Clear update interrupt flag
        TIM6->SR = 0;

        // Toggle LED2
        GPIOA->ODR ^= (1U << 5);
    }
}

int main(void) {
    Peripherals_Init();

    while (1) {
    }
}

 void NMI_Handler(void)
{
	while(1){};
}

 void HardFault_Handler(void)
{
	while(1){};
}

 void MemManage_Handler(void)
{
	while(1){};
}

 void BusFault_Handler(void)
{
	while(1){};
}

 void UsageFault_Handler(void)
{
	while(1){};
}