// =============================================================
// MOTOR TEST - TM4C123 LaunchPad + BTS7960 (standalone)
//
// Same pins as the main firmware:
//   PB6 = RPWM   PB7 = LPWM   PE3 = R_EN   PE4 = L_EN
//   PA0/PA1 = UART0 (COM port, 115200)  - prints what it is doing
//   On-board LED shows the phase: GREEN fwd, BLUE rev, RED stop
//
// Repeats forever:
//   1. FWD 100 % - PB6 driven as a plain GPIO HIGH (no PWM involved)   3 s
//   2. STOP                                                            1 s
//   3. REV 100 % - PB7 plain GPIO HIGH                                 3 s
//   4. STOP                                                            1 s
//   5. FWD  60 % - hardware PWM 20 kHz on PB6                          3 s
//   6. STOP                                                            1 s
//   7. REV  60 % - hardware PWM 20 kHz on PB7                          3 s
//   8. STOP                                                            1 s
//
// If 1/3 spin but 5/7 don't  -> PWM problem.
// If nothing spins           -> measure with the multimeter during phase 1
//                               (see the notes at the bottom).
// =============================================================

#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/pin_map.h"
#include "driverlib/pwm.h"
#include "driverlib/uart.h"

#define SYS_CLOCK_HZ    80000000UL
#define PWM_FREQ_HZ     20000UL
#define PWM_LOAD        (SYS_CLOCK_HZ / PWM_FREQ_HZ)    // 4000 counts

#define RPWM_PIN        GPIO_PIN_6      // PB6
#define LPWM_PIN        GPIO_PIN_7      // PB7
#define R_EN            GPIO_PIN_3      // PE3
#define L_EN            GPIO_PIN_4      // PE4

#define LED_RED         GPIO_PIN_1      // PF1
#define LED_BLUE        GPIO_PIN_2      // PF2
#define LED_GREEN       GPIO_PIN_3      // PF3

static void DelayMs(uint32_t ms)
{
    // SysCtlDelay = 3 cycles per loop
    SysCtlDelay((SYS_CLOCK_HZ / 3000UL) * ms);
}

static void Print(const char *s)
{
    while (*s)
    {
        UARTCharPut(UART0_BASE, *s++);
    }
}

static void Led(uint8_t pins)
{
    GPIOPinWrite(GPIO_PORTF_BASE, LED_RED | LED_BLUE | LED_GREEN, pins);
}

static void EnablePeriph(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p))
    {
    }
}

// ---------- plain GPIO mode (no PWM) ----------
static void PinsAsGPIO(void)
{
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN);
    GPIOPinWrite(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN, 0);
}

// ---------- hardware PWM mode ----------
static void PinsAsPWM(void)
{
    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinConfigure(GPIO_PB7_M0PWM1);
    GPIOPinTypePWM(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
}

static void Stop(void)
{
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    PinsAsGPIO();                                        // both inputs LOW
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);       // driver off
    Led(LED_RED);
    Print("STOP\r\n");
    DelayMs(1000);
}

int main(void)
{
    uint32_t width60 = (PWM_LOAD * 60UL) / 100UL;
    uint32_t cycle = 0;

    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);  // 80 MHz

    EnablePeriph(SYSCTL_PERIPH_GPIOA);
    EnablePeriph(SYSCTL_PERIPH_GPIOB);
    EnablePeriph(SYSCTL_PERIPH_GPIOE);
    EnablePeriph(SYSCTL_PERIPH_GPIOF);
    EnablePeriph(SYSCTL_PERIPH_UART0);

    // UART0 on PA0/PA1
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, SYS_CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE |
                        UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);

    // LEDs
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, LED_RED | LED_BLUE | LED_GREEN);

    // Enables
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, R_EN | L_EN);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);

    // PWM0 generator 0, 20 kHz
    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);
    EnablePeriph(SYSCTL_PERIPH_PWM0);
    PWMGenConfigure(PWM0_BASE, PWM_GEN_0,
                    PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, PWM_LOAD);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, width60);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, width60);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    PWMGenEnable(PWM0_BASE, PWM_GEN_0);

    PinsAsGPIO();

    Print("\r\n=== MOTOR TEST (BTS7960) ===\r\n");
    Print("PB6=RPWM PB7=LPWM PE3=R_EN PE4=L_EN\r\n");

    while (1)
    {
        cycle++;
        Print("--- cycle ---\r\n");

        // 1. Forward 100 %, plain GPIO
        PinsAsGPIO();
        GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
        GPIOPinWrite(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN, RPWM_PIN);
        Led(LED_GREEN);
        Print("FWD 100% (GPIO)  PB6=HIGH PB7=LOW EN=HIGH\r\n");
        DelayMs(3000);
        Stop();

        // 3. Reverse 100 %, plain GPIO
        PinsAsGPIO();
        GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
        GPIOPinWrite(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN, LPWM_PIN);
        Led(LED_BLUE);
        Print("REV 100% (GPIO)  PB6=LOW PB7=HIGH EN=HIGH\r\n");
        DelayMs(3000);
        Stop();

        // 5. Forward 60 %, hardware PWM
        PinsAsPWM();
        GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, true);
        Led(LED_GREEN);
        Print("FWD 60% (PWM 20kHz on PB6)\r\n");
        DelayMs(3000);
        Stop();

        // 7. Reverse 60 %, hardware PWM
        PinsAsPWM();
        GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
        PWMOutputState(PWM0_BASE, PWM_OUT_1_BIT, true);
        Led(LED_BLUE);
        Print("REV 60% (PWM 20kHz on PB7)\r\n");
        DelayMs(3000);
        Stop();
    }
}

// -------------------------------------------------------------
// MULTIMETER CHECKS (black probe on Tiva GND), during phase 1 (GREEN LED):
//   PB6  ~3.3 V      PB7 ~0 V      PE3 ~3.3 V      PE4 ~3.3 V
//   BTS7960 VCC pin  3.3 V or 5 V
//   BTS7960 B+ to B- ~12 V
//   BTS7960 M+ to M- ~12 V   (if 12 V here but motor still, motor/wire fault)
// -------------------------------------------------------------
