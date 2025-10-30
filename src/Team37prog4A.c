/***********************************************
* TEAM 37: J. PARK and J. FONTANA
* CPEG222 Project4A, 10/31/25
* NucleoF446RE Continuous Rotation Servo 
***********************************************/
#include "stm32f4xx.h"
#include "SSD_Array.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <math.h> 

#define BTN_PIN 13 //PC13
#define BTN_PORT GPIOC
#define FREQUENCY 16000000

#define SERVO3_PIN 6 //PC6
#define SERVO3_PORT GPIOC

#define ENCODER_PIN 7 //PC7
#define ENCODER_PORT GPIOC

#define PWM_FREQUENCY 50 // 50 Hz for servo control

int angle = 0;
int min_pulse_width = 32; // minimum encoder pulse width in microseconds
int max_pulse_width = 1076; // maximum encoder pulse width in microseconds
int cw_pulse_width = 1400; //1450 for slower movement;
int ccw_pulse_width = 1600; //1550 for slower movement;

int pulse_width = 1500; // initial pulse width to stop servo
volatile uint32_t last_rising = 0;
volatile uint32_t last_falling = 0;
volatile uint8_t waiting_for_falling = 0;
volatile int DigitSelect = 0;
volatile int adc_value = 0;

void configure_button_interrupt(void) {
   RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration controller clock
   RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Enable GPIOC clock
   EXTI->IMR |= (1 << BTN_PIN); // Unmask EXTI13
   EXTI->FTSR |= (1 << BTN_PIN); // Trigger on falling edge
   BTN_PORT->MODER &= ~(3 << (BTN_PIN * 2)); // Set BTN_PIN as input by clearing MODER bits
   SYSCFG->EXTICR[3] |= (2<< (1*4));
   NVIC_EnableIRQ(EXTI15_10_IRQn); // Enable EXTI line[15:10] interrupts in NVIC
   NVIC_SetPriority(EXTI15_10_IRQn, 0); // Set priority (lower than TIM2 and TIM5)
}

void systick_init(void) {
    SysTick_Config(FREQUENCY); // Configure SysTick for 1s interrupts
    NVIC_SetPriority(SysTick_IRQn, 0); // Set SysTick priority (highest)
}
void sysTick_IRQHandler(void) {
    adc_value = ADC1->DR; // Read ADC value

    if(adc_vlaue <)
    
}
void TIM8_init (void){
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN; // Enable TIM8 clock
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Enable GPIOC clock
    // Set PC6 to alternate function (AF3 for TIM8_CH1)
    GPIOC->MODER &= ~(0x3 << (SERVO3_PIN * 2));
    GPIOC->MODER |=  (0x2 << (SERVO3_PIN * 2)); // Alternate function
    GPIOC->AFR[0] &= ~(0xF << (SERVO3_PIN * 4));
    GPIOC->AFR[0] |=  (0x3 << (SERVO3_PIN * 4)); // AF3 = TIM8

    // Configure TIM8 for PWM output on CH1 (PC6)
    TIM8->PSC = 15; // Prescaler: (16MHz/16 = 1MHz, 1usec period)
    TIM8->ARR = 19999; // Period for 50 Hz
    TIM8->CCR1 = 1500; // Duty cycle (1.5 ms pulse width to stop movement)
    TIM8->CCMR1 &= ~(TIM_CCMR1_OC1M);
    TIM8->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos); // PWM mode 1
    TIM8->CCMR1 |= TIM_CCMR1_OC1PE; // Preload enable
    TIM8->CCER |= TIM_CCER_CC1E; // Enable CH1 output (PC6)

    TIM8->CR1 |= TIM_CR1_ARPE; // Auto-reload preload enable
    TIM8->EGR = TIM_EGR_UG; // Generate update event
    TIM8->CR1 |= TIM_CR1_CEN; // Enable timer
}

void TIM3_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN; // Enable TIM3 clock
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Enable GPIOC clock

    // Set PC7 to alternate function (AF2 for TIM3_CH2)
    GPIOC->MODER &= ~(0x3 << (ENCODER_PIN * 2));
    GPIOC->MODER |=  (0x2 << (ENCODER_PIN * 2)); // Alternate function
    GPIOC->AFR[0] &= ~(0xF << (ENCODER_PIN * 4));
    GPIOC->AFR[0] |=  (0x2 << (ENCODER_PIN * 4)); // AF2 = TIM3

    // Configure TIM3 for PWM input on CH2 (PC7)
    TIM3->PSC = 15; // Prescaler: (16MHz/16 = 1MHz, 1usec period)
    TIM3->ARR = 0xFFFF; // Max ARR value
    TIM3->CCMR1 |= TIM_CCMR1_CC2S_0; // CC2 channel is configured as input, IC2 is mapped on TI2
    TIM3->CCER |= TIM_CCER_CC2E; // Enable capture from CH2
    TIM3->SMCR |= TIM_SMCR_SMS_2 | TIM_SMCR_SMS_1; // Reset mode: counter resets on rising edge of TI2
    TIM3->CR1 |= TIM_CR1_CEN; // Enable timer
}
void TIM3_IRQHandler(void) {
    if (TIM3->SR & TIM_SR_CC2IF) { // Check if capture/compare 2 interrupt flag is set
        uint32_t captured_value = TIM3->CCR1; // Read captured value
        if (!waiting_for_falling) {
            last_rising = captured_value;
            waiting_for_falling = 1;
            // Switch to capture falling edge
            TIM3->CCER |= TIM_CCER_CC1P; // Set to falling edge
        } else {
            last_falling = captured_value;
            // Calculate pulse width considering timer overflow
            if (last_falling >= last_rising)
                pulse_width = last_falling - last_rising;
            else
                pulse_width = (0xFFFF - last_rising) + last_falling + 1;
            // Switch back to capture rising edge
            TIM3->CCER &= ~TIM_CCER_CC2P; // Set to rising edge
            waiting_for_falling = 0;
        }
    }
}

void ADC_IRQHandler(void) {
    if (ADC1->SR & ADC_SR_EOC) { // Check if end of conversion flag is set
        uint32_t captured_value = ADC1->DR; // Read captured value
        if (!waiting_for_falling) {
            last_rising = captured_value;
            waiting_for_falling = 1;
            // Switch to capture falling edge
            TIM3->CCER |= TIM_CCER_CC1P; // Set to falling edge
        } else {
            last_falling = captured_value;
            // Calculate pulse width considering timer overflow
            if (last_falling >= last_rising)
                pulse_width = last_falling - last_rising;
            else
                pulse_width = (0xFFFF - last_rising) + last_falling + 1;
            // Switch back to capture rising edge
            TIM3->CCER &= ~TIM_CCER_CC2P; // Set to rising edge
            waiting_for_falling = 0;
        }
    }
}

void tim2_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    TIM2->PSC = 15;
    TIM2->ARR = 499;
    TIM2->DIER |= TIM_DIER_UIE;
    TIM2->SR &= ~TIM_SR_UIF;
    NVIC_EnableIRQ(TIM2_IRQn);
    NVIC_SetPriority(TIM2_IRQn, 1);
    TIM2->CR1 |= TIM_CR1_CEN; // Start timer (only once)
}

void TIM2_IRQHandler(void){
   if (TIM2->SR & TIM_SR_UIF) { 
        SSD_update(DigitSelect, (int)(measure_distance() * 100) , 2);
        DigitSelect = (DigitSelect + 1) % 4; // Cycle through 0-3
       TIM2->SR &= ~TIM_SR_UIF; // clear the update interrupt flag
       }
   }

   void uart_send_char(char c) {
   while (!(USART2->SR & USART_SR_TXE)); // Wait until transmit data register is empty
   USART2->DR = c; // Send character
}

void uart2_send_string(const char* str) {
   while (*str) {
       uart_send_char(*str++);
   }
}

void uart2_send_int32(int32_t num) {
   char buffer[12]; // Enough for -2147483648 and null terminator
   snprintf(buffer, sizeof(buffer), "%ld", num);
   uart2_send_string(buffer);
}


void send_serial_data(void) {
    

}

int main (void) {
    UART2_Init();
    SSD_init(); // Initialize SSD
    configure_button_interrupt();
    systick_init();
    TIM8_init(); // Initialize TIM8 for servo PWM
    TIM3_init(); // Initialize TIM3 for encoder input capture
    tim2_init(); // Initialize TIM2 for SSD refresh

   while(1) {
    
   }
}
