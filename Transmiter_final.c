#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "inc/hw_types.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/uart.h"
#include "driverlib/adc.h"

void UART1_Init(void) {
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_UART1) || !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB));

    GPIOPinConfigure(GPIO_PB0_U1RX);
    GPIOPinConfigure(GPIO_PB1_U1TX);
    GPIOPinTypeUART(GPIO_PORTB_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART1_BASE, SysCtlClockGet(), 9600,
                        (UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE));
    UARTEnable(UART1_BASE);
}

void ADC0_Init(void) {
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0) || !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB));

    GPIOPinTypeADC(GPIO_PORTB_BASE, GPIO_PIN_4 | GPIO_PIN_5);

    ADCSequenceConfigure(ADC0_BASE, 2, ADC_TRIGGER_PROCESSOR, 0);
    ADCSequenceStepConfigure(ADC0_BASE, 2, 0, ADC_CTL_CH10);                              // Step 0: PB4
    ADCSequenceStepConfigure(ADC0_BASE, 2, 1, ADC_CTL_CH11 | ADC_CTL_IE | ADC_CTL_END);   // Step 1: PB5
    ADCSequenceEnable(ADC0_BASE, 2);
    ADCIntClear(ADC0_BASE, 2);
}

void Button_Init(void) {
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF));
    GPIOPinTypeGPIOInput(GPIO_PORTF_BASE, GPIO_PIN_4);
    GPIOPadConfigSet(GPIO_PORTF_BASE, GPIO_PIN_4,
                     GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPU);
}

void ADC0_ReadBoth(uint32_t *valPB4, uint32_t *valPB5) {
    uint32_t adcBuffer[4];   // Sequencer 2 FIFO depth is 4

    ADCProcessorTrigger(ADC0_BASE, 2);
    while (!ADCIntStatus(ADC0_BASE, 2, false));
    ADCIntClear(ADC0_BASE, 2);

    ADCSequenceDataGet(ADC0_BASE, 2, adcBuffer);
    *valPB4 = adcBuffer[0];  // 0 - 4095
    *valPB5 = adcBuffer[1];  // 0 - 4095
}

void UART1_SendString(const char *str) {
    while (*str != '\0') {
        UARTCharPut(UART1_BASE, *str++);
    }
}

#define PRESS_SAMPLES    3
#define RELEASE_SAMPLES  2

int Button_Debounced(void) {
    static int state = 0;      // debounced state: 1 = pressed
    static int count = 0;      // consecutive samples that disagree with state

    int raw = (GPIOPinRead(GPIO_PORTF_BASE, GPIO_PIN_4) == 0) ? 1 : 0;

    if (raw == state) {
        count = 0;
    } else {
        count++;
        if (count >= (raw ? PRESS_SAMPLES : RELEASE_SAMPLES)) {
            state = raw;
            count = 0;
        }
    }
    return state;
}

int main(void) {
    SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);

    UART1_Init();
    ADC0_Init();
    Button_Init();

    char txBuffer[24];
    uint32_t adcPB4, adcPB5;

    while (1) {
        ADC0_ReadBoth(&adcPB4, &adcPB5);

        int btn = Button_Debounced();

        snprintf(txBuffer, sizeof(txBuffer), "%lu,%lu,%d\n",
                 (unsigned long)adcPB4, (unsigned long)adcPB5, btn);
        UART1_SendString(txBuffer);


        //printf("%u,%u,%d\n",adcPB4,adcPB5,btn);
        SysCtlDelay(SysCtlClockGet() / 3 / 40);   // ~25 ms, about 40 packets/s
    }
}
