#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/debug.h"
#include "driverlib/gpio.h"
#include "driverlib/sysctl.h"

#include "driverlib/pin_map.h"
#include "driverlib/rom.h"
#include "driverlib/rom_map.h"
#include "inc/hw_ints.h"

// Interrupciones
#include "driverlib/interrupt.h"
#include "driverlib/timer.h"
#include "inc/tm4c1294ncpdt.h"

// uart
#include "driverlib/uart.h"
#include "utils/uartstdio.c"
#include "string.h"

// pwm
#include "driverlib/pwm.h"
#include "inc/hw_memmap.h"

// adc
#include "driverlib/adc.h"

uint32_t reloj;
volatile uint32_t width;

#ifdef DEBUG
void __error__(char *pcFilename, uint32_t ui32Line) {
    while(1);
}
#endif

void timer1A_handler(void);
void timer2A_handler(void);
void timer3A_handler(void);
void timer4A_handler(void);

int state=0;
uint32_t FS  = 120000000/100; // frecuencia del timer
uint32_t FS2 = 120000000/100;
uint32_t FS3 = 120000000/100;
uint32_t FS4 = 120000000/100;

char data[50];
char comand[50];
int vel[2];
int vel2[1];

int flagMotor1=0;
int flagMotor2=0;
int flagMotor3=0;
int flagmainMotor1=0;
int flagLeds=0;
int flagMosfet = 0;

int motvel1[2];
int motvel2[2];
int motvel3[2];
int mainvel1[2];

int leds[4];
int mosfet[6];

// “millis” pero configurado en µs con SysTick
volatile uint32_t g_millis = 0;
volatile uint32_t g_btn_t_start = 0;
volatile uint32_t g_btn_t_end   = 0;
volatile uint32_t g_btn_last_edge_ms = 0;
volatile uint32_t g_btn_last_duration = 0;
volatile bool     g_btn_down = false;
volatile bool     g_duration_ready = false;

// ====== ADC (PD3 -> AIN4) ======
uint32_t g_adc_value = 0;
uint32_t g_last_adc_print_us = 0;  // para limitar tasa de impresión

int interpolar(int valor, int entrada_min, int entrada_max, int salida_min, int salida_max) {
    valor = (valor <= entrada_min) ? entrada_min : valor;
    valor = (valor >= entrada_max) ? entrada_max : valor;
    double porcentaje = (valor - entrada_min) / (double)(entrada_max - entrada_min);
    int resultado = salida_min + porcentaje * (salida_max - salida_min);
    return resultado;
}

int main(void) {
    // Reloj a 120 MHz
    SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ | SYSCTL_OSC_MAIN | SYSCTL_USE_PLL | SYSCTL_CFG_VCO_480),120000000);

    // SysTick “en µs”
    SysTickPeriodSet(120000000 / 1000000);   // 1 µs
    SysTickIntEnable();
    SysTickEnable();

    // habilitacion de pines
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPION);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOG);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOA);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOJ);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOK);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOL);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOM);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOH);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOP);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOD); // PD3 para ADC (AIN4)

    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_PWM1);

    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER1);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER2);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER3);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER4);

    SysCtlPeripheralEnable(SYSCTL_PERIPH_UART0);

    // ========= ADC0 para leer PD3 (AIN4) =========
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);
    // PD3 como analógico
    GPIOPinTypeADC(GPIO_PORTD_BASE, GPIO_PIN_3);
    // Secuencia 3: una sola conversión por trigger de CPU
    ADCSequenceConfigure(ADC0_BASE, 3, ADC_TRIGGER_PROCESSOR, 0);
    // Paso único leyendo canal 4 (AIN4 = PD3)
    ADCSequenceStepConfigure(ADC0_BASE, 3, 0, ADC_CTL_CH4 | ADC_CTL_IE | ADC_CTL_END);
    ADCSequenceEnable(ADC0_BASE, 3);
    ADCIntClear(ADC0_BASE, 3);

    // Timers
    TimerConfigure(TIMER1_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER1_BASE, TIMER_A, FS2);
    IntEnable(INT_TIMER1A);
    TimerIntEnable(TIMER1_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER1_BASE, TIMER_A);
    IntMasterEnable();

    TimerConfigure(TIMER2_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER2_BASE, TIMER_A, FS3);
    IntEnable(INT_TIMER2A);
    TimerIntEnable(TIMER2_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER2_BASE, TIMER_A);
    IntMasterEnable();

    TimerConfigure(TIMER3_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER3_BASE, TIMER_A, FS);
    IntEnable(INT_TIMER3A);
    TimerIntEnable(TIMER3_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER3_BASE, TIMER_A);
    IntMasterEnable();

    TimerConfigure(TIMER4_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER4_BASE, TIMER_A, FS);
    IntEnable(INT_TIMER4A);
    TimerIntEnable(TIMER4_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER4_BASE, TIMER_A);
    IntMasterEnable();

    // UART
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE,0x03);
    UARTStdioConfig(0,9600,120000000);

    // PINS ENABLES
    GPIOPinTypeGPIOOutput(GPIO_PORTN_BASE, 0xF);
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, 0x11);
    GPIOPinTypeGPIOOutput(GPIO_PORTL_BASE, 0xC);
    GPIOPinTypeGPIOOutput(GPIO_PORTK_BASE, 0xC0);
    GPIOPinTypeGPIOOutput(GPIO_PORTM_BASE, 0xB);
    GPIOPinTypeGPIOOutput(GPIO_PORTH_BASE, 0xF);
    GPIOPinTypeGPIOOutput(GPIO_PORTP_BASE, 0x04);

    // PWM
    GPIOPinConfigure(GPIO_PF1_M0PWM1);
    GPIOPinConfigure(GPIO_PF2_M0PWM2);
    GPIOPinConfigure(GPIO_PF3_M0PWM3);
    GPIOPinConfigure(GPIO_PG0_M0PWM4);
    GPIOPinConfigure(GPIO_PG1_M0PWM5);
    GPIOPinConfigure(GPIO_PK4_M0PWM6);
    GPIOPinConfigure(GPIO_PK5_M0PWM7);

    GPIOPinTypePWM(GPIO_PORTF_BASE,GPIO_PIN_1);
    GPIOPinTypePWM(GPIO_PORTF_BASE,GPIO_PIN_2);
    GPIOPinTypePWM(GPIO_PORTF_BASE,GPIO_PIN_3);
    GPIOPinTypePWM(GPIO_PORTG_BASE,GPIO_PIN_0);
    GPIOPinTypePWM(GPIO_PORTG_BASE,GPIO_PIN_1);
    GPIOPinTypePWM(GPIO_PORTK_BASE,GPIO_PIN_4);
    GPIOPinTypePWM(GPIO_PORTK_BASE,GPIO_PIN_5);

    width=10000;
    PWMGenConfigure(PWM0_BASE,PWM_GEN_0,PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenConfigure(PWM0_BASE,PWM_GEN_1,PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenConfigure(PWM0_BASE,PWM_GEN_2,PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenConfigure(PWM0_BASE,PWM_GEN_3,PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE,PWM_GEN_0,width);
    PWMGenPeriodSet(PWM0_BASE,PWM_GEN_1,width);
    PWMGenPeriodSet(PWM0_BASE,PWM_GEN_2,width);
    PWMGenPeriodSet(PWM0_BASE,PWM_GEN_3,width);

    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_1,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_2,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_3,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_4,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_5,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_6,width);
    PWMPulseWidthSet(PWM0_BASE,PWM_OUT_7,width);

    PWMGenEnable(PWM0_BASE,PWM_GEN_0);
    PWMGenEnable(PWM0_BASE,PWM_GEN_1);
    PWMGenEnable(PWM0_BASE,PWM_GEN_2);
    PWMGenEnable(PWM0_BASE,PWM_GEN_3);

    PWMOutputState(PWM0_BASE,(PWM_OUT_1_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_2_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_3_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_4_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_5_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_6_BIT),true);
    PWMOutputState(PWM0_BASE,(PWM_OUT_7_BIT),true);

    UARTprintf("\r\nTM4C1294 listo @9600. Leyendo ADC en PD3 (AIN4)...\r\n");

    while(1){
    // Comandos por UART
    while(UARTCharsAvail(UART0_BASE)){
        UARTgets(data,50);
        strcpy(comand, strtok(data, ","));

        if(strcmp(comand, "motor")==0){
            char *token = strtok(NULL, ",");
            if (token != NULL){
                vel[0] = atoi(token);
                token = strtok(NULL, ",");
                if (token != NULL){
                    vel[1] = atoi(token);
                }
                flagmainMotor1 = 1;
            }
        } else {
            flagmainMotor1=0;
        }

        if(strcmp(comand, "leds")==0){
            char *token = strtok(NULL, ",");
            if (token != NULL){
                leds[0] = atoi(token);
                token = strtok(NULL, ",");
                if (token != NULL){
                    leds[1] = atoi(token);
                    token = strtok(NULL, ",");
                    if (token != NULL){
                        leds[2] = atoi(token);
                        token = strtok(NULL, ",");
                        if (token != NULL){
                            leds[3] = atoi(token);
                        }
                    }
                }
            }
        } else {
            flagLeds=0;
        }

        if(strcmp(comand, "mosfet") == 0) {
            char *token = strtok(NULL, ",");
            if (token != NULL) {
                mosfet[0] = atoi(token);
                token = strtok(NULL, ",");
                if (token != NULL) {
                    mosfet[1] = atoi(token);
                    token = strtok(NULL, ",");
                    if (token != NULL) {
                        mosfet[2] = atoi(token);
                        token = strtok(NULL, ",");
                        if (token != NULL) {
                            mosfet[3] = atoi(token);
                            token = strtok(NULL, ",");
                            if (token != NULL) {
                                mosfet[4] = atoi(token);
                                token = strtok(NULL, ",");
                                if (token != NULL) {
                                    mosfet[5] = atoi(token);
                                    flagMosfet = 1;
                                }
                            }
                        }
                    }
                }
            }
        } else {
            flagMosfet = 0;
        }

        if(strcmp(comand, "gripper")==0){
            char *token = strtok(NULL, ",");
            if (token != NULL){
                vel2[0] = atoi(token);
            }
        }
    }

    // ======= LECTURA ADC PD3 (AIN4) =======
    ADCProcessorTrigger(ADC0_BASE, 3);
    while(!ADCIntStatus(ADC0_BASE, 3, false)) { }
    ADCIntClear(ADC0_BASE, 3);
    ADCSequenceDataGet(ADC0_BASE, 3, &g_adc_value);

    // ----------- BOTÓN ANALÓGICO (histeresis 2000 / 1500) -----------
    bool active = (g_adc_value >= 3000);   // PRESIONADO si sube por encima de 2000

    if (active && !g_btn_down) {
        g_btn_down = true;
        g_btn_t_start = g_millis;          // inicio (µs)
    } 
    else if (!active && g_btn_down && g_adc_value <= 2900) {
        g_btn_down = false;
        g_btn_t_end = g_millis;            // fin (µs)
        g_btn_last_duration = g_btn_t_end - g_btn_t_start;
        g_duration_ready = true;
    }

    // Cuando haya una duración lista, enviamos (µs)
    if (g_duration_ready) {
        g_duration_ready = false;
        UARTprintf("%u\r\n", g_btn_last_duration);
    }

    SysCtlDelay(120000); // ~1 ms @120MHz (evita saturar la UART)
}

}

void SysTickIntHandler(void) {
    g_millis++;  // incrementa cada 1 µs
}
void GPIOQIntHandler(void) {
    uint32_t status = GPIOIntStatus(GPIO_PORTQ_BASE, true);
    GPIOIntClear(GPIO_PORTQ_BASE, status);

    if (status & GPIO_INT_PIN_0) {
        uint32_t now = g_millis; // en µs

        // Con pull-down: reposo = 0. Activo cuando sube a 1.
        bool active = (GPIOPinRead(GPIO_PORTQ_BASE, GPIO_PIN_0) != 0);

        if (active && !g_btn_down) {
            g_btn_down = true;
            g_btn_t_start = now;
        } 
        else if (!active && g_btn_down) {
            g_btn_down = false;
            g_btn_t_end = now;
            g_btn_last_duration = g_btn_t_end - g_btn_t_start; // µs
            g_duration_ready = true;
        }
    }
}
void timer1A_handler(void) {
    TimerIntClear(TIMER1_BASE, TIMER_A);
    GPIOPinWrite(GPIO_PORTN_BASE, 0x02, (leds[0] == 1) ? 0x02 : 0x00);
    GPIOPinWrite(GPIO_PORTN_BASE, 0x01, (leds[1] == 1) ? 0x01 : 0x00);
    GPIOPinWrite(GPIO_PORTF_BASE, 0x10, (leds[2] == 1) ? 0x10 : 0x00);
    GPIOPinWrite(GPIO_PORTF_BASE, 0x01, (leds[3] == 1) ? 0x01 : 0x00);
}

void timer2A_handler(void) {
   TimerIntClear(TIMER2_BASE, TIMER_A);
   if (flagMosfet == 1) {
        GPIOPinWrite(GPIO_PORTM_BASE, 0x08, mosfet[0] ? 0x08 : 0x00);
        GPIOPinWrite(GPIO_PORTH_BASE, 0x04, mosfet[1] ? 0x04 : 0x00);
        GPIOPinWrite(GPIO_PORTH_BASE, 0x08, mosfet[2] ? 0x08 : 0x00);
        GPIOPinWrite(GPIO_PORTN_BASE, 0x04, mosfet[3] ? 0x04 : 0x00);
        GPIOPinWrite(GPIO_PORTN_BASE, 0x08, mosfet[4] ? 0x08 : 0x00);
        GPIOPinWrite(GPIO_PORTP_BASE, 0x04, mosfet[5] ? 0x04 : 0x00);
   }
}

void timer3A_handler(void) {
    TimerIntClear(TIMER3_BASE, TIMER_A);

    if(vel[0]<0){
        GPIOPinWrite(GPIO_PORTH_BASE, 0x02, 0x02);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_1,interpolar(vel[0]*-1,0,100,10000,1));
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_2,0);
    } else {
        GPIOPinWrite(GPIO_PORTH_BASE, 0x02, 0x02);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_1,0);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_2,interpolar(vel[0],0,100,10000,1));
    }

    if(vel[1]<0){
        GPIOPinWrite(GPIO_PORTH_BASE, 0x01, 0x01);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_4,interpolar(vel[1]*-1,0,100,10000,1));
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_3,0);
    } else {
        GPIOPinWrite(GPIO_PORTH_BASE, 0x01, 0x01);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_4,0);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_3,interpolar(vel[1],0,100,10000,1));
    }

    if(vel[0]==0){
        GPIOPinWrite(GPIO_PORTH_BASE, 0x01, 0x00);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_3,0);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_4,0);
    }
    else if(vel[1]==0){
        GPIOPinWrite(GPIO_PORTH_BASE, 0x02, 0x00);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_1,0);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_2,0);
    }
}

void timer4A_handler(void) {
    TimerIntClear(TIMER4_BASE, TIMER_A);
    if(vel2[0]<0){
        GPIOPinWrite(GPIO_PORTL_BASE, 0xC, 0x04);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_7,interpolar(vel2[0]*-1,0,100,1,10000));
    } else {
        GPIOPinWrite(GPIO_PORTL_BASE, 0xC, 0x08);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_7,interpolar(vel2[0],0,100,1,10000));
    }
    if(vel2[0]==0){
        GPIOPinWrite(GPIO_PORTL_BASE, 0xC, 0x0);
        PWMPulseWidthSet(PWM0_BASE,PWM_OUT_7,0);
    }
}