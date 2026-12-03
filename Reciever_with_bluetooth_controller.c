#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdio.h>
#include <inc/hw_memmap.h>
#include <inc/hw_gpio.h>
#include <inc/hw_types.h>
#include <inc/hw_ints.h>
#include <driverlib/sysctl.h>
#include <driverlib/gpio.h>
#include <driverlib/interrupt.h>
#include <driverlib/timer.h>
#include <driverlib/adc.h>
#include <inc/hw_adc.h>
#include <driverlib/pin_map.h>
#include <driverlib/pwm.h>
#include "driverlib/uart.h"

#define DEAD_LO   2000
#define DEAD_HI   2180
#define MIN_DUTY  20
#define MAX_DUTY  65
volatile int servo_angle = 0;
  char rxBuffer[24];
    uint8_t idx = 0;
    volatile uint32_t adcPB4 = 2048;   // neutral defaults
    volatile uint32_t adcPB5 = 2048;

    void DC_Motor(void){
        uint32_t duty;
        uint32_t v = adcPB5;          // read once
        if (v > 4095) v = 4095;       // reject bad values

        if (v >= DEAD_LO && v <= DEAD_HI) {
            GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2, 0);
            PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, false);
            return;
        }

        if (v < DEAD_LO) {
            duty = MIN_DUTY + ((DEAD_LO - v) * (MAX_DUTY - MIN_DUTY)) / DEAD_LO;
            GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2, GPIO_PIN_1);
        } else {
            duty = MIN_DUTY + ((v - DEAD_HI) * (MAX_DUTY - MIN_DUTY)) / (4095 - DEAD_HI);
            GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2, GPIO_PIN_2);
        }

        if (duty > MAX_DUTY) duty = MAX_DUTY;
        PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, duty);
        PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, true);
    }



void Servo_Motor(void){
    uint32_t pulse_ticks = 0;

    pulse_ticks = 1000 + ((adcPB4 * 1000) / 4095);

    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, pulse_ticks);

}


void configure(void){
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    SysCtlPWMClockSet(SYSCTL_PWMDIV_16);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2);
 SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
 SysCtlPWMClockSet(SYSCTL_PWMDIV_16);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_UART1) || !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB));

    GPIOPinConfigure(GPIO_PB0_U1RX);
    GPIOPinConfigure(GPIO_PB1_U1TX);
    GPIOPinTypeUART(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART1_BASE, SysCtlClockGet(), 9600,
                        (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
    UARTEnable(UART1_BASE);
    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinTypePWM(GPIO_PORTB_BASE, GPIO_PIN_6);
    PWMGenConfigure(PWM0_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, 20000);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1500);
    PWMGenEnable(PWM0_BASE, PWM_GEN_0);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, true);

    GPIOPinConfigure(GPIO_PE4_M0PWM4);
    GPIOPinTypePWM(GPIO_PORTE_BASE, GPIO_PIN_4);
    PWMGenConfigure(PWM0_BASE, PWM_GEN_2, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_2, 100);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, 1);
    PWMGenEnable(PWM0_BASE, PWM_GEN_2);
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, true);

}

int main(void)
 vgffv     {
     SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);

    configure();
    while(1){
        Servo_Motor();
        DC_Motor();
        while (UARTCharsAvail(UART1_BASE)) {
            char c = (char)UARTCharGet(UART1_BASE);

            if (c == '\n') {
                rxBuffer[idx] = '\0';
                idx = 0;

                char *comma = strchr(rxBuffer, ',');
                if (comma != NULL) {
                    *comma = '\0';
                    int a = atoi(rxBuffer);
                    int b = atoi(comma + 1);
                    if (a >= 0 && a <= 4095 && b >= 0 && b <= 4095) {
                        adcPB4 = a;
                        adcPB5 = b;
                    }
                    printf("PB4: %u, PB5: %u\n", (unsigned int)adcPB4, (unsigned int)adcPB5);
                }
            } else if ((c >= '0' && c <= '9') || c == ',') {
                if (idx < sizeof(rxBuffer) - 1) {
                    rxBuffer[idx++] = c;
                } else {
                    idx = 0; // Reset on overflow/noise
                }
            }
        }
    }
}
