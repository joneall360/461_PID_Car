#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <driverlib/adc.h>
#include <driverlib/pwm.h>
#include <driverlib/interrupt.h>
#include <driverlib/systick.h>
#include <inc/hw_memmap.h>
#include <inc/hw_i2c.h>
#include <inc/hw_types.h>
#include <driverlib/sysctl.h>
#include <driverlib/gpio.h>
#include <driverlib/i2c.h>
#include <driverlib/pin_map.h>

#define SYS_CLOCK_HZ       16000000UL
#define I2C_WAIT_LIMIT    200000UL
#define EMPTY_REPORT_LIMIT 4U
#define CHIP_ID_BMI160     0xD1U
static uint8_t sensor_address;
static char console_buffer[256];
#define REG_CHIP_ID        0x00U
#define REG_ERROR          0x02U
#define REG_PMU_STATUS     0x03U
#define REG_DATA           0x0CU
#define REG_STATUS         0x1BU
#define REG_ACC_CONF       0x40U
#define REG_ACC_RANGE      0x41U
#define REG_GYR_CONF       0x42U
#define REG_GYR_RANGE      0x43U
#define REG_COMMAND        0x7EU

typedef struct {
    int16_t ax, ay, az;
    int16_t gx, gy, gz;
    int32_t ax_mg, ay_mg, az_mg;
    int32_t gx_mdps, gy_mdps, gz_mdps;
} IMU_Data;

volatile IMU_Data imu;
static bool imu_initialized;
volatile uint32_t imu_samples;

/* Blocking delay at the configured 16 MHz system clock. */
static void Delay_Ms(uint32_t milliseconds){
    uint32_t i;
    for(i = 0; i < milliseconds; i++){
        SysCtlDelay(SYS_CLOCK_HZ / 3000UL);
    }
}

/* Print an integer as fixed-point with three decimal places.
 * Input 1000 -> 1.000; -250 -> -0.250.
 */
static void Print_Fixed3(int32_t value){
    char text[20], reverse[10];
    uint32_t magnitude, whole, fraction;
    uint32_t count = 0, position = 0;
    if(value < 0){
        text[position++] = '-';
        magnitude = (uint32_t)(-(value + 1)) + 1UL;
    } else {
        magnitude = (uint32_t)value;
    }
    whole = magnitude / 1000UL;
    fraction = magnitude % 1000UL;
    do {
        reverse[count++] = (char)('0' + whole % 10UL);
        whole /= 10UL;
    } while(whole != 0UL);
    while(count != 0UL) text[position++] = reverse[--count];
    text[position++] = '.';
    text[position++] = (char)('0' + fraction / 100UL);
    text[position++] = (char)('0' + (fraction / 10UL) % 10UL);
    text[position++] = (char)('0' + fraction % 10UL);
    text[position] = '\0';
    fputs(text, stdout);
}

static void Config_I2C0(void){
    const uint8_t pins = GPIO_PIN_2 | GPIO_PIN_3;

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_I2C0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB)){}
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C0)){}

    GPIOPinTypeGPIOInput(GPIO_PORTB_BASE, pins);
    Delay_Ms(100);

    SysCtlPeripheralReset(SYSCTL_PERIPH_I2C0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C0)){}

    GPIOPinConfigure(GPIO_PB2_I2C0SCL);
    GPIOPinConfigure(GPIO_PB3_I2C0SDA);
    GPIOPinTypeI2CSCL(GPIO_PORTB_BASE, GPIO_PIN_2);
    GPIOPinTypeI2C(GPIO_PORTB_BASE, GPIO_PIN_3);
    I2CMasterInitExpClk(I2C0_BASE, SysCtlClockGet(), false);
    Delay_Ms(1);
}

static bool I2C_Run(uint32_t command, bool stop_on_nack){
    uint32_t remaining = I2C_WAIT_LIMIT;
    uint32_t status, raw;

    /* Clear the previous command's completion before starting this one. */
    I2CMasterIntClear(I2C0_BASE);
    I2CMasterControl(I2C0_BASE, command);

    do {
        raw = HWREG(I2C0_BASE + I2C_O_MRIS);
        if((raw & (I2C_MRIS_RIS | I2C_MRIS_CLKRIS)) != 0U){
            break;
        }
        --remaining;
    } while(remaining != 0U);

    status = HWREG(I2C0_BASE + I2C_O_MCS);
    if(remaining != 0U &&
        (raw & I2C_MRIS_CLKRIS) == 0U &&
        (status & (I2C_MCS_BUSY | I2C_MCS_ERROR |
                   I2C_MCS_ARBLST | I2C_MCS_CLKTO)) == 0U){
        return true;
    }

    if(stop_on_nack && remaining != 0U &&
        (raw & I2C_MRIS_CLKRIS) == 0U &&
        (status & (I2C_MCS_BUSY | I2C_MCS_ARBLST |
                   I2C_MCS_CLKTO)) == 0U &&
        (status & (I2C_MCS_ADRACK | I2C_MCS_DATACK)) != 0U){
        I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        remaining = I2C_WAIT_LIMIT;
        while(remaining != 0U && I2CMasterBusBusy(I2C0_BASE)){
            --remaining;
        }
    }

    return false;
}

static bool I2C_Write8(uint8_t reg, uint8_t value){
    I2CMasterSlaveAddrSet(I2C0_BASE, sensor_address, false);
    I2CMasterDataPut(I2C0_BASE, reg);
    if(!I2C_Run(I2C_MASTER_CMD_BURST_SEND_START, true)){
        return false;
    }

    I2CMasterDataPut(I2C0_BASE, value);
    if(!I2C_Run(I2C_MASTER_CMD_BURST_SEND_FINISH, false)){
        return false;
    }

    Delay_Ms(1);
    return true;
}

static bool I2C_Read(uint8_t reg, uint8_t *bytes, uint32_t length){
    uint32_t i, command;

    I2CMasterSlaveAddrSet(I2C0_BASE, sensor_address, false);
    I2CMasterDataPut(I2C0_BASE, reg);
    if(!I2C_Run(I2C_MASTER_CMD_BURST_SEND_START, true)){
        return false;
    }

    /* The write phase left the bus active. START here is a repeated START. */
    I2CMasterSlaveAddrSet(I2C0_BASE, sensor_address, true);
    for(i = 0; i < length; ++i){
        if(length == 1U){
            command = I2C_MASTER_CMD_SINGLE_RECEIVE;
        } else if(i == 0U){
            command = I2C_MASTER_CMD_BURST_RECEIVE_START;
        } else if(i == length - 1U){
            command = I2C_MASTER_CMD_BURST_RECEIVE_FINISH;
        } else {
            command = I2C_MASTER_CMD_BURST_RECEIVE_CONT;
        }

        if(!I2C_Run(command, i < length - 1U)){
            return false;
        }
        bytes[i] = (uint8_t)I2CMasterDataGet(I2C0_BASE);
    }
    return true;
}

/* Decode signed little-endian values without relying on unsigned casting. */
static int16_t Signed16(const uint8_t *p){
    uint16_t value = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    if(value & 0x8000U) return (int16_t)((int32_t)value - 65536L);
    return (int16_t)value;
}

bool Config_IMU(void){
    uint8_t id, value, settings[4];

    Config_I2C0();
    for(sensor_address = 0x68U; sensor_address <= 0x69U; sensor_address++){
        if(I2C_Read(REG_CHIP_ID, &id, 1) && id == CHIP_ID_BMI160) break;
        if(I2CMasterBusy(I2C0_BASE) || I2CMasterBusBusy(I2C0_BASE)) return false;
    }
    if(sensor_address > 0x69U) return false;

    /* Reset the sensor before configuring its measurement modes. */
    if(!I2C_Write8(REG_COMMAND, 0xB6U)) return false;
    Delay_Ms(100);
    if(!I2C_Read(REG_CHIP_ID, &id, 1) || id != CHIP_ID_BMI160){
        return false;
    }
    if(!I2C_Write8(REG_COMMAND, 0x11U)) return false; /* Accel normal */
    Delay_Ms(10);
    if(!I2C_Write8(REG_COMMAND, 0x15U)) return false; /* Gyro normal */
    Delay_Ms(100);
    if(!I2C_Write8(REG_ACC_CONF, 0x28U)) return false;  /* 100 Hz, normal BW */
    if(!I2C_Write8(REG_ACC_RANGE, 0x03U)) return false; /* +/- 2 g */
    if(!I2C_Write8(REG_GYR_CONF, 0x28U)) return false;  /* 100 Hz, normal BW */
    if(!I2C_Write8(REG_GYR_RANGE, 0x03U)) return false; /* +/- 250 deg/s */

    if(!I2C_Read(REG_ACC_CONF, settings, 4)) return false;
    if(settings[0] != 0x28U || settings[1] != 0x03U ||
       settings[2] != 0x28U || settings[3] != 0x03U) return false;
    if(!I2C_Read(REG_PMU_STATUS, &value, 1) || (value & 0x3CU) != 0x14U) return false;
    if(!I2C_Read(REG_ERROR, &value, 1) || value != 0U) return false;

    Delay_Ms(20);
    return true;
}

bool def_run_IMU(void){
    uint8_t status, bytes[12];
    IMU_Data next;
    static int16_t previous[6];
    static bool have_previous;
    int16_t axes[6];
    uint32_t i;
    if(!I2C_Read(REG_STATUS, &status, 1)){
        imu_initialized = false;
        return false;
    }
    if((status & 0xC0U) != 0xC0U) return false;
    if(!I2C_Read(REG_DATA, bytes, 12)){
        imu_initialized = false;
        return false;
    }
    /* Average two fresh samples. Use the first one directly at startup. */
    for(i = 0; i < 6; i++){
        int16_t raw = Signed16(&bytes[2U * i]);
        axes[i] = have_previous ? (int16_t)(((int32_t)raw + previous[i]) / 2) : raw;
        previous[i] = raw;
    }
    have_previous = true;
    next.gx = axes[0];
    next.gy = axes[1];
    next.gz = axes[2];
    next.ax = axes[3];
    next.ay = axes[4];
    next.az = axes[5];
    next.ax_mg = ((int32_t)next.ax * 1000L) / 16384L;
    next.ay_mg = ((int32_t)next.ay * 1000L) / 16384L;
    next.az_mg = ((int32_t)next.az * 1000L) / 16384L;
    /* 131.2 counts/(degree/sec): multiply by 10000/1312 for mdps. */
    next.gx_mdps = ((int32_t)next.gx * 10000L) / 1312L;
    next.gy_mdps = ((int32_t)next.gy * 10000L) / 1312L;
    next.gz_mdps = ((int32_t)next.gz * 10000L) / 1312L;
    imu = next; /* Update only after the entire read succeeds. */
    imu_samples++;
    return true;
}

static void Print_IMU(void){
    fputs("IMU Accel[g] X=", stdout); Print_Fixed3(imu.ax_mg);
    fputs(" Y=", stdout); Print_Fixed3(imu.ay_mg);
    fputs(" Z=", stdout); Print_Fixed3(imu.az_mg);
    fputs(" | Gyro[deg/s] X=", stdout); Print_Fixed3(imu.gx_mdps);
    fputs(" Y=", stdout); Print_Fixed3(imu.gy_mdps);
    fputs(" Z=", stdout); Print_Fixed3(imu.gz_mdps);

}

#define AXIS_MASK 0x0FFFU
#define CONTROL_HZ 200U

/* Joystick mode. Both axes are 0..4095; unused fields are zero.
 * Bits 0..11 X, 12..13 mode (0), 14..15 reserved, 16..27 Y,
 * 28 UP, 29 DOWN, 30 LEFT, 31 RIGHT. Byte 0 is sent first.
 */
static uint32_t Pack_Joystick(uint32_t steer, uint32_t throttle){
    return (steer & AXIS_MASK) | ((throttle & AXIS_MASK) << 16);
}

/* One writer publishes a complete 32-bit word for the car. */
static volatile uint32_t received_packet = 0x08000800U;
static volatile uint32_t applied_packet = 0x08000800U;
static volatile uint32_t report_ticks;
static volatile int servo_angle = 90;
static volatile uint32_t servo_ticks = 1500;
static volatile uint32_t motor_duty;
static volatile uint32_t motor_direction;

/* Move 1/4 of the remaining distance per 5 ms tick, rounding toward target. */
static uint32_t Smooth_Axis(uint32_t current, uint32_t target){
    if(target >= current) return current + (target - current + 3U) / 4U;
    return current - (current - target + 3U) / 4U;
}

void def_run_steer(uint32_t packet){
    static uint32_t filtered = 2048U;
    uint32_t steer = packet & AXIS_MASK;

    filtered = Smooth_Axis(filtered, steer);
    servo_angle = 45 + (filtered * 90U) / 4095U;
    servo_ticks = 1000U + (filtered * 1000U) / 4095U;
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, servo_ticks);
}

void def_run_rear_axle(uint32_t packet){
    static uint32_t filtered = 2048U;
    uint32_t throttle = (packet >> 16) & AXIS_MASK;
    uint32_t pulse_ticks = 0;
    uint32_t speed = 0;
    uint32_t direction = 0;

    filtered = Smooth_Axis(filtered, throttle);

    /* Disable enable for zero output; a pulse width of zero is invalid. */
    if(filtered >= 1950 && filtered <= 2150){
        motor_duty = 0;
        motor_direction = 0;
        PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, false);
        GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1, 0);
        return;
    }
    else if(filtered < 1950){
        /* 1949..0 increases speed in the PE0 direction. */
        speed = 1950 - filtered;
        pulse_ticks = (speed * 99) / 1950;
        direction = GPIO_PIN_0;
    }
    else{
        /* 2151..4095 increases speed in the PE1 direction. */
        speed = filtered - 2150;
        pulse_ticks = (speed * 99) / (4095 - 2150);
        direction = GPIO_PIN_1;
    }

    /* Period is 100 ticks; valid active widths here are 1..99 ticks. */
    if(pulse_ticks == 0) pulse_ticks = 1;
    motor_duty = pulse_ticks; /* 100 ticks per period */
    motor_direction = direction;
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1, direction);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_4, pulse_ticks);
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, true);
}

/* Both motors use the same packet, even if the next packet arrives late. */
void SysTickISR(void){
    static uint32_t ticks;
    uint32_t packet = received_packet;
    def_run_steer(packet);
    def_run_rear_axle(packet);
    applied_packet = packet;

    if(++ticks == CONTROL_HZ / 2U){
        ticks = 0;
        report_ticks++;
    }
}

void configure(void){
    SysCtlClockSet(SYSCTL_SYSDIV_1 | SYSCTL_USE_OSC |
                  SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB)){}
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOE)){}
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_PWM0)){}
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_ADC0)){}

    /* 16 MHz / 16 = 1 MHz: each PWM tick is one microsecond. */
    SysCtlPWMClockSet(SYSCTL_PWMDIV_16);
    GPIOPinTypeADC(GPIO_PORTB_BASE, GPIO_PIN_5 | GPIO_PIN_4);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_0 | GPIO_PIN_1, 0);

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
    PWMOutputState(PWM0_BASE, PWM_OUT_4_BIT, false);

    ADCHardwareOversampleConfigure(ADC0_BASE, 0); /* One raw conversion per axis. */
    ADCSequenceDisable(ADC0_BASE, 2);
    ADCSequenceConfigure(ADC0_BASE, 2, ADC_TRIGGER_PROCESSOR, 1);
    ADCSequenceStepConfigure(ADC0_BASE, 2, 0, ADC_CTL_CH11);
    ADCSequenceStepConfigure(ADC0_BASE, 2, 1, ADC_CTL_CH10 | ADC_CTL_IE | ADC_CTL_END);
    ADCIntClear(ADC0_BASE, 2);
    ADCIntDisable(ADC0_BASE, 2); /* Poll the raw completion flag in main. */
    ADCSequenceEnable(ADC0_BASE, 2);

    /* Car-side filtering runs independently of joystick arrivals and reporting. */
    SysTickDisable();
    SysTickPeriodSet(SYS_CLOCK_HZ / CONTROL_HZ);
    SysTickIntRegister(SysTickISR);
    SysTickIntEnable();
}

static void Print_Packet(uint32_t packet){
    unsigned byte_index, bit;
    fputs("Packet B0..B3:", stdout);
    for(byte_index = 0; byte_index < 4; byte_index++){
        putchar(' ');
        for(bit = 8; bit > 0; bit--){
            putchar(((packet >> (8U * byte_index + bit - 1U)) & 1U) ? '1' : '0');
        }
    }
    putchar('\n');
}

static void Print_Readings(bool fresh_imu){
    uint32_t packet, pulse, duty, direction;
    int angle;

    /* Copy one control update before sending the line to CCS. */
    IntMasterDisable();
    packet = applied_packet;
    angle = servo_angle;
    pulse = servo_ticks;
    duty = motor_duty;
    direction = motor_direction;
    IntMasterEnable();

    printf("Servo PB5=%u cmd=%d deg %u us | Motor PB4=%u duty=%u%% ",
           (unsigned)(packet & AXIS_MASK), angle, (unsigned)pulse,
           (unsigned)((packet >> 16) & AXIS_MASK), (unsigned)duty);
    if(direction == GPIO_PIN_1) fputs("PE1", stdout);
    else if(direction == GPIO_PIN_0) fputs("PE0", stdout);
    else fputs("off", stdout);
    putchar('\n');
    if(fresh_imu) Print_IMU();
    else fputs("IMU --", stdout);
    putchar('\n');
    Print_Packet(packet);
    fflush(stdout);
}

int main(void){
    uint32_t last_report = 0, empty_reports = 0;
    bool fresh_imu = false;
    uint32_t sample[2];

    configure();
    setvbuf(stdout, console_buffer, _IOFBF, sizeof(console_buffer));
    imu_initialized = Config_IMU();
    IntMasterEnable();
    ADCProcessorTrigger(ADC0_BASE, 2);
    SysTickEnable();

    while(1){
        if(ADCIntStatus(ADC0_BASE, 2, false)){
            ADCIntClear(ADC0_BASE, 2);
            ADCSequenceDataGet(ADC0_BASE, 2, sample);
            ADCProcessorTrigger(ADC0_BASE, 2);
            /* Local handoff today; a future receiver supplies this same word. */
            received_packet = Pack_Joystick(sample[0], sample[1]);
        }
        if(imu_initialized && def_run_IMU()) fresh_imu = true;

        if(report_ticks != last_report){
            last_report = report_ticks;
            Print_Readings(fresh_imu && imu_initialized);
            if(fresh_imu) empty_reports = 0;
            else if(imu_initialized && ++empty_reports >= EMPTY_REPORT_LIMIT){
                imu_initialized = false;
            }
            fresh_imu = false;
        }
    }
}
