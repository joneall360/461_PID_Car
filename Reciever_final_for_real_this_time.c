#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include <inc/hw_memmap.h>
#include <inc/hw_gpio.h>
#include <inc/hw_types.h>
#include <inc/hw_ints.h>
#include <driverlib/sysctl.h>
#include <driverlib/gpio.h>
#include <driverlib/interrupt.h>
#include <driverlib/timer.h>
#include <driverlib/pin_map.h>
#include <driverlib/pwm.h>
#include <driverlib/uart.h>
#include <driverlib/fpu.h>
#include <stdio.h>



#define CLOCK_HZ        16000000UL


#define DEAD_LO         2000
#define DEAD_HI         2180
#define STICK_REST      2090
#define MIN_DUTY        20
#define MAX_DUTY        65

#define DC_PWM_PERIOD   200


#define LOOP_HZ         200
#define DT              (1.0f / LOOP_HZ)


#define MOTOR_SIGN      (-1.0f)
#define WALL_DIST_CM    38U
#define WARN_DIST_CM    75U
#define AVOID_TICKS     90U
#define ECHO_MIN_US     100U
#define ECHO_MAX_US     25000U

#define RGB_PORT_BASE   GPIO_PORTF_BASE
#define RGB_RED_PIN     GPIO_PIN_1
#define RGB_BLUE_PIN    GPIO_PIN_2
#define RGB_GREEN_PIN   GPIO_PIN_3
#define RGB_ALL_PINS    (RGB_RED_PIN | RGB_BLUE_PIN | RGB_GREEN_PIN)

#define RX_TIMEOUT_TICKS 50


char rxBuffer[24];
uint8_t idx = 0;
volatile uint32_t adcPB4 = 2048;
volatile uint32_t adcPB5 = STICK_REST;
volatile uint8_t  autoReq = 0;
volatile uint32_t rxAge = 0;
volatile uint32_t goodPkts = 0;
volatile uint32_t badPkts  = 0;

volatile uint32_t rise = 0;
volatile uint32_t fall = 0;
volatile uint32_t pulse = 0;
volatile uint32_t distanceCm = 0;
volatile bool haveRise = false;
volatile bool echoDone = false;



static void RGB_Set(bool red, bool green, bool blue){
    uint8_t val = 0;
    if (red)   val |= RGB_RED_PIN;
    if (green) val |= RGB_GREEN_PIN;
    if (blue)  val |= RGB_BLUE_PIN;
    GPIOPinWrite(RGB_PORT_BASE, RGB_ALL_PINS, val);
}

static void RGB_Update_Auto(uint32_t d){
    if (d == 0U) {
        RGB_Set(false, false, false);
    } else if (d < WALL_DIST_CM) {
        RGB_Set(true, false, false);     // Red: too close (< 38 cm)
    } else if (d < WARN_DIST_CM) {
        RGB_Set(true, true, false);      // Yellow: almost too close (38..74 cm)
    } else {
        RGB_Set(false, true, false);     // Green: clear (>= 75 cm)
    }
}



void DC_Motor(void){
    uint32_t duty;
    uint32_t v = adcPB5;
    if (v > 4095) v = 4095;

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
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, duty * (DC_PWM_PERIOD / 100));
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, true);
}

void Servo_Motor(void){
    uint32_t v = adcPB4;
    if (v > 4095) v = 4095;
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1000 + ((v * 1000) / 4095));
}



static void Motor_Set(float pct){
    pct *= MOTOR_SIGN;
    if (pct > 95.0f)  pct = 95.0f;
    if (pct < -95.0f) pct = -95.0f;

    if (fabsf(pct) < 1.0f){
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2, 0);
        PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, false);
        return;
    }

    uint32_t ticks = (uint32_t)(fabsf(pct) * (DC_PWM_PERIOD / 100.0f));
    if (ticks < 1) ticks = 1;
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2,
                 pct > 0 ? GPIO_PIN_2 : GPIO_PIN_1);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, ticks);
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, true);
}



void sendstartpulse(void){
    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);

    haveRise = false;
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_3, GPIO_PIN_3);
    SysCtlDelay(53);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_3, 0);
}

void echo(void){
    TimerIntClear(TIMER2_BASE, TIMER_CAPA_EVENT);

    if (GPIOPinRead(GPIO_PORTF_BASE, GPIO_PIN_4) & GPIO_PIN_4) {
        rise = TimerValueGet(TIMER2_BASE, TIMER_A);
        haveRise = true;
    } else if (haveRise) {
        fall = TimerValueGet(TIMER2_BASE, TIMER_A);
        haveRise = false;

        if (rise >= fall) {
            pulse = rise - fall;
        } else {
            pulse = (rise - fall) & 0xFFFFFF;
        }

        uint32_t pulseUs = pulse / 16U;
        if (pulseUs >= ECHO_MIN_US && pulseUs <= ECHO_MAX_US) {
            distanceCm = pulseUs / 58U;
            echoDone = true;
        }
    }
}



void configure(void){
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART1);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER1);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER2);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB) ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE) ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF) ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_PWM0)  ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_UART1) ||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER0)||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER1)||
           !SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER2));

    SysCtlPWMClockSet(SYSCTL_PWMDIV_16);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, GPIO_PIN_1 | GPIO_PIN_2);

    GPIOPinTypeGPIOOutput(RGB_PORT_BASE, RGB_ALL_PINS);
    RGB_Set(false, false, false);

    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_3);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_3, 0);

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
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_2, DC_PWM_PERIOD);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, 1);
    PWMGenEnable(PWM0_BASE, PWM_GEN_2);
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, false);

    TimerConfigure(TIMER1_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER1_BASE, TIMER_A, (CLOCK_HZ / 10U) - 1U);
    TimerIntRegister(TIMER1_BASE, TIMER_A, sendstartpulse);
    TimerIntEnable(TIMER1_BASE, TIMER_TIMA_TIMEOUT);
    TimerIntClear(TIMER1_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER1_BASE, TIMER_A);

    GPIOPinConfigure(GPIO_PF4_T2CCP0);
    GPIOPinTypeTimer(GPIO_PORTF_BASE, GPIO_PIN_4);
    TimerConfigure(TIMER2_BASE, TIMER_CFG_SPLIT_PAIR | TIMER_CFG_A_CAP_TIME);
    TimerControlEvent(TIMER2_BASE, TIMER_A, TIMER_EVENT_BOTH_EDGES);
    TimerPrescaleSet(TIMER2_BASE, TIMER_A, 0xFF);
    TimerLoadSet(TIMER2_BASE, TIMER_A, 0xFFFF);
    TimerIntRegister(TIMER2_BASE, TIMER_A, echo);
    TimerIntClear(TIMER2_BASE, TIMER_CAPA_EVENT);
    TimerIntEnable(TIMER2_BASE, TIMER_CAPA_EVENT);
    TimerEnable(TIMER2_BASE, TIMER_A);


    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, SysCtlClockGet() / LOOP_HZ - 1);
    TimerEnable(TIMER0_BASE, TIMER_A);

    IntMasterEnable();
}


static void UART_Poll(void){
    while (UARTCharsAvail(UART1_BASE)) {
        char c = (char)UARTCharGet(UART1_BASE);

        if (c == '\n') {
            rxBuffer[idx] = '\0';
            idx = 0;

            char *c1 = strchr(rxBuffer, ',');
            if (c1 != NULL) {
                *c1 = '\0';
                int w = 0;
                char *c2 = strchr(c1 + 1, ',');
                if (c2 != NULL) { *c2 = '\0'; w = atoi(c2 + 1); }

                int a = atoi(rxBuffer);
                int b = atoi(c1 + 1);
                if (a >= 0 && a <= 4095 && b >= 0 && b <= 4095) {
                    adcPB4 = a;
                    adcPB5 = b;
                    autoReq = (w == 1);
                    rxAge = 0;
                    goodPkts++;
                } else {
                    badPkts++;
                }
            } else {
                badPkts++;
            }
        } else if ((c >= '0' && c <= '9') || c == ',') {
            if (idx < sizeof(rxBuffer) - 1) {
                rxBuffer[idx++] = c;
            } else {
                idx = 0;
                badPkts++;
            }
        }
    }
}

int main(void)
{
    SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
    FPUEnable();
    FPULazyStackingEnable();

    configure();

    static uint32_t avoidTimer = 0;
    static bool autoActive = false;
    static uint32_t printDiv = 0;

    while(1){
        UART_Poll();

        if (TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT) {
            TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);

            if (rxAge < 1000) rxAge++;
            bool linkOk = (rxAge < RX_TIMEOUT_TICKS);

            if (!linkOk) {
                adcPB5 = STICK_REST;
                autoReq = 0;
            }

            bool wantAuto = linkOk && (autoReq != 0);

            if (!wantAuto) {
                autoActive = false;
                avoidTimer = 0;
                RGB_Set(false, false, false);
                Servo_Motor();
                DC_Motor();
            } else {
                autoActive = true;
                uint32_t d = distanceCm;
                RGB_Update_Auto(d);

                if (avoidTimer > 0U) {
                    avoidTimer--;
                    Motor_Set(-35.0f);
                    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 2000);
                } else if (d > 0U && d < WALL_DIST_CM) {
                    avoidTimer = AVOID_TICKS;
                    Motor_Set(-35.0f);
                    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 2000);
                } else {
                    Motor_Set(35.0f);
                    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1500);
                }
            }


        }
    }
}
