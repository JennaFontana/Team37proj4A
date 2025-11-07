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

/* Function Prototypes */
int main(void) __attribute__((used));
void send_trigger_pulse(void);
void ADC1_init(void);
uint16_t ADC1_read(void);

// USART2 definitions for serial output
#define USART_TX_PIN 2  // PA2
#define USART_RX_PIN 3  // PA3
#define USART_BAUDRATE 115200
#define UART_PORT GPIOA

#define BTN_PIN 13 //PC13
#define BTN_PORT GPIOC
#define FREQUENCY 16000000

#define TRIG_PORT GPIOA
#define TRIG_PIN 4 // PA4

#define SPEED_PORT GPIOB
#define SPEED_PIN 0 // PC0

#define ENCODER_PIN 7 //PC7
#define ENCODER_PORT GPIOC

volatile uint32_t start_time = 0;
volatile uint32_t end_time = 0;
volatile uint32_t pulse_width_us = 0;

volatile bool displayCm = true; // true for cm, false for inches
volatile float displayValue = 0.0;
volatile int DigitSelect = 0; // Current digit to update on SSD
volatile float distance = 0.0; 
volatile int pulse_us = 1500; // Initial pulse width for servo (1.5 ms = stop)

#define ECHO_PORT GPIOB      // Using GPIOB for PB0
#define ECHO_PIN 0    // PB0

volatile uint32_t currentEdge = 0;
volatile uint32_t seconds = 0;
volatile int current_angle = 0;
volatile uint32_t last_rising = 0;
volatile uint32_t last_falling = 0;
volatile uint32_t pulse_width = 0;
volatile uint8_t waiting_for_falling = 0;
volatile uint8_t digitSelect = 0;
int offsetDeg = 235;

int min_pulse_width = 1280; // minimum encoder pulse width in microseconds
int max_pulse_width = 1720; // maximum encoder pulse width in microseconds
int cw_pulse_width = 1400; //1450 for slower movement;
int ccw_pulse_width = 1600; //1550 for slower movement;
volatile bool PAUSE = false;
volatile bool counter_clockwise = false;


#define SERVO3_PIN 6 // PC6
#define SERV0_PORT GPIOA
int angle =0;

float measure_distance(void) {
    if (displayCm){
        distance = pulse_width_us / 58.3; 
    } else {
        distance = pulse_width_us / 148.0;
    }
    if (distance > 99.99) {
        distance = 99.99; // Cap at 99.99
    }
    return distance;
}

void systick_init(void) {
  SysTick_Config(FREQUENCY); 
  NVIC_SetPriority(SysTick_IRQn, 0);
}

void SysTick_Handler(void) {
    send_trigger_pulse();  // trigger the sensor
}

void tim5_init(void) {
   RCC->APB1ENR |= RCC_APB1ENR_TIM5EN;
   TIM5->PSC = 15; // Prescaler for 1 MHz timer clock (16 MHz / 16)
   TIM5->ARR = 0xFFFFFFFF; // Auto-reload for 50 ms at 16 MHz / 16
   TIM5->CR1 |= TIM_CR1_CEN; // Start timer
    TIM5->DIER |= TIM_DIER_UIE; // Enable update interrupt
   NVIC_EnableIRQ(TIM5_IRQn);
   NVIC_SetPriority(TIM5_IRQn, 1); // Lower priority than TIM2
}
void TIM5_IRQHandler(void) {
   if (TIM5->SR & TIM_SR_UIF) { // check if update interrupt flag is set
    TIM5->CR1 &= ~TIM_CR1_CEN; // Stop timer
    TRIG_PORT->ODR &= ~(1 << TRIG_PIN); // Ensure trigger pin is low
       TIM5->SR &= ~TIM_SR_UIF; // clear the update interrupt flag
   }
}


void EXTI0_IRQHandler(void) {
   if(EXTI->PR & (1 << 0)) {  // Check pending bit for PB0
       if (ECHO_PORT->IDR & (1 << ECHO_PIN)) { // Rising edge detected
           start_time = TIM5->CNT; // Capture start time
       } else { // Falling edge detected
           end_time = TIM5->CNT; // Capture end time
           if (end_time >= start_time) {
               pulse_width_us = end_time - start_time; // Calculate pulse width in microseconds
           } else {
               // Handle timer overflow
               pulse_width_us = (0xFFFFFFFF - start_time) + end_time;
           }
           pulse_width_us /= 16; // Convert timer ticks to microseconds (1 tick = 1us)

       }
       EXTI->PR |= (1 << ECHO_PIN);  // Clear pending bit
   }
}


void trig_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; // Enable GPIOA clock
    TRIG_PORT->MODER &= ~(3 << (TRIG_PIN * 2)); // Clear mode bits
    TRIG_PORT->MODER |= (1 << (TRIG_PIN * 2));  // Set as output
}
void send_trigger_pulse(void) {
    TRIG_PORT->ODR |= (1 << TRIG_PIN);     // Set TRIG high
    for (volatile int i = 0; i < 160; i++); // Delay ~10 µs (assuming 16 MHz CPU)
    TRIG_PORT->ODR &= ~(1 << TRIG_PIN);    // Set TRIG low
}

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

void EXTI15_10_IRQHandler(void) {
   if(EXTI->PR & (1 << BTN_PIN)) {  // Check pending bit for PC13
     if (!PAUSE) {
        PAUSE = true; // Pause sequencea
    } else {
        PAUSE = false; // Resume sequence
        counter_clockwise = !counter_clockwise; 
   }
}
}

void configure_echo_interrupt(void) {
   RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; // Enable GPIOB clock
   RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration controller clock
   EXTI->IMR |= (1 << ECHO_PIN); // Unmask EXTI0
   EXTI->RTSR |= (1 << ECHO_PIN); // Trigger on rising edge
   EXTI->FTSR |= (1 << ECHO_PIN); // Trigger on falling edge
   ECHO_PORT->MODER &= ~(3 << (ECHO_PIN * 2)); // Set ECHO_PIN as input by clearing MODER bits
   SYSCFG->EXTICR[0] &= ~(0xF << (0 * 4)); // Clear EXTI0 bits
   SYSCFG->EXTICR[0] |= (1 << (0 * 4));    // Map EXTI0 to PB0
   NVIC_EnableIRQ(EXTI0_IRQn); // Enable EXTI0 interrupt in NVIC
   NVIC_SetPriority(EXTI0_IRQn, 1); // Set priority (lower than TIM2)
}

//void configure_speed_interrupt(void) {
  // RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN; // Enable GPIOB clock
  // RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; // Enable system configuration controller clock
   //EXTI->IMR |= (1 << SPEED_PIN); // Unmask EXTI0
   //EXTI->FTSR |= (1 << SPEED_PIN); // Trigger on falling edge
   //SPEED_PORT->MODER &= ~(3 << (SPEED_PIN * 2)); // Set SPEED_PIN as input by clearing MODER bits
   //SYSCFG->EXTICR[0] &= ~(0xF << (0 * 4)); // Clear EXTI0 bits
   //SYSCFG->EXTICR[0] |= (1 << (0 * 4));    // Map EXTI0 to PB0
   //NVIC_EnableIRQ(EXTI0_IRQn); // Enable EXTI0 interrupt in NVIC
   //NVIC_SetPriority(EXTI0_IRQn, 1); // Set priority (lower than TIM2)
//}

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


void USART2_init(void) {
    // Enable GPIOA and USART2 clocks
   RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
   RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; 
  
   // Configure USART2 pins (PA2 and PA3)
   GPIOA->MODER &= ~(0x3 << (USART_TX_PIN * 2) | 0x3 << (USART_RX_PIN * 2));
   GPIOA->MODER |= 0x2 << (USART_TX_PIN * 2) | 0x2 << (USART_RX_PIN * 2); // Alternate function
   GPIOA->AFR[0] |= 0x7 << (USART_TX_PIN * 4) | 0x7 << (USART_RX_PIN * 4); // AF7 for USART2
  
   // Configure USART2
   USART2->BRR = FREQUENCY / USART_BAUDRATE; // Set baud rate (APB1 clock is SystemCoreClock/4)
   USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE; // Enable TX, RX, and USART
}
//Part B
void TIM8_init (void){
   RCC->APB2ENR |= RCC_APB2ENR_TIM8EN; // Enable TIM8 clock
   RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN; // Enable GPIOC clock
   // Set PC6 to alternate function (AF3 for TIM8_CH1)
   GPIOC->MODER &= ~(0x3 << (SERVO3_PIN * 2));
   GPIOC->MODER |=  (0x2 << (SERVO3_PIN * 2)); // Alternate function
   GPIOC->AFR[0] &= ~(0xF << (SERVO3_PIN * 4));
   GPIOC->AFR[0] |=  (0x3 << (SERVO3_PIN * 4)); // AF3 = TIM8


   GPIOC->OTYPER &= ~(1 << SERVO3_PIN); // push-pull
   GPIOC->OSPEEDR &= ~(0x3 << (SERVO3_PIN * 2));
   GPIOC->OSPEEDR |=  (0x2 << (SERVO3_PIN * 2)); // high speed


   // Configure TIM8 for PWM output on CH1 (PC6)
   TIM8->PSC = 15; // 1 µs tick
    TIM8->ARR = 19999; // 20 ms period = 50 Hz
    TIM8->CCR1 = 1500; // pulse width (in µs)
   TIM8->CCMR1 &= ~(TIM_CCMR1_OC1M);
   TIM8->CCMR1 |= (6 << TIM_CCMR1_OC1M_Pos); // PWM mode 1
   TIM8->CCMR1 |= TIM_CCMR1_OC1PE; // Preload enable
   TIM8->CCER |= TIM_CCER_CC1E; // Enable CH1 output (PC6)


   // For advanced-control timers (TIM8) the main output must be enabled
   // using the BDTR MOE bit or outputs will stay inactive even if CC1E is set.
   TIM8->BDTR |= TIM_BDTR_MOE;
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
   TIM3->PSC = 15; // 16 MHz / 16 = 1 MHz timer clock (1us resolution)
   TIM3->ARR = 0xFFFF;
   TIM3->CCMR1 &= ~(0x3 << 8); // CC2S bits for CH2
   TIM3->CCMR1 |= (0x01 << 8); // CC2: IC2 mapped to TI2
   TIM3->CCER &= ~(TIM_CCER_CC2P | TIM_CCER_CC2NP); // Rising edge
   TIM3->CCER |= TIM_CCER_CC2E; // Enable capture on CH2
   TIM3->DIER |= TIM_DIER_CC2IE; // Enable capture/compare 2 interrupt
   TIM3->CR1 |= TIM_CR1_CEN;
   NVIC_EnableIRQ(TIM3_IRQn); // Enable TIM3 interrupt in NVIC
}

void TIM3_IRQHandler(void) {
  if (TIM3->SR & TIM_SR_CC2IF) { // Check if CC2IF is set
       TIM3->SR &= ~TIM_SR_CC2IF; // Clear interrupt flag
       if (!waiting_for_falling) {
           last_rising = TIM3->CCR2;
           // Switch to capture falling edge
           TIM3->CCER |= TIM_CCER_CC2P; // Set to falling edge
           waiting_for_falling = 1;
       } else {
           last_falling = TIM3->CCR2;
           if (last_falling >= last_rising){
               if (last_falling - last_rising < 1100)
               pulse_width = last_falling - last_rising;
               current_angle = (pulse_width - min_pulse_width)*360/(max_pulse_width - min_pulse_width);
           } else
               pulse_width = (0xFFFF - last_rising) + last_falling + 1;
           // Switch back to capture rising edge
           TIM3->CCER &= ~TIM_CCER_CC2P; // Set to rising edge
           waiting_for_falling = 0;
       }
   }
}

void set_servo_angle(int angle) {
   if (current_angle > angle) {
       TIM8->CCR1 = ccw_pulse_width
   } else {
       TIM8->CCR1 = cw_pulse_width;
   }
}


void set_servo_speed(int angle) {
   if (angle < 0) angle = 0;
   if (angle > 360) angle = 360;
   int pulse_width = min_pulse_width + (max_pulse_width - min_pulse_width) / 360;
   TIM8->CCR1 = pulse_width;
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
    float range;
    if (displayCm) {
        range = pulse_width_us / 58.3f;
    } else {
        range = pulse_width_us / 148.0f;
    }

    char buffer[64];
    snprintf(buffer, sizeof(buffer),
             "angle(deg): %d, pulsewidth (us): %lu, range: %.2f %s\r\n",
             angle, pulse_width_us, range, displayCm ? "cm" : "inch");
    uart2_send_string(buffer);
}

void ADC1_init(void) {
   RCC->APB2ENR |= RCC_APB2ENR_ADC1EN; // Enable ADC1 clock
   RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN; // Enable GPIOA clock

   // Configure PA0 as analog input (ADC Channel 0)
   GPIOA->MODER |= (3 << (0 * 2)); // Set PA0 to analog mode
    GPIOA->PUPDR &= ~(3 << (0 * 2)); // No pull-up/pull-down

   ADC1->SQR3 = 0; // First conversion in regular sequence is channel 0
   ADC1->SMPR2 |= (3 << (0 * 3)); // Sample time for channel 0: 480 cycles
   ADC1->CR2 |= ADC_CR2_ADON; // Enable ADC1
}

uint16_t ADC1_read(void) {
    ADC1->CR2 |= ADC_CR2_SWSTART;        // Start conversion
    while (!(ADC1->SR & ADC_SR_EOC));    // Wait for end of conversion
    return ADC1->DR;                     // Return 0–4095 result
}


int main(void) {
   // Initialize all peripherals
   USART2_init();
   systick_init();
   tim2_init();   
   tim5_init();
   configure_button_interrupt();
   SSD_init();
   trig_init();
   configure_echo_interrupt();
   TIM8_init();
   ADC1_init();
   ADC1_read();

   while(1) {
    for (int i = 0; i <= 360; i += 10) {
        if (PAUSE){
            angle = i; 
        }
        if (counter_clockwise) {
            send_trigger_pulse();
            set_servo_speed(i);
            send_serial_data();
        }
        else {
            send_trigger_pulse();
            set_servo_speed(360 - i);
            send_serial_data();
        }
    }
}
}
