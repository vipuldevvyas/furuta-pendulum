// SIMPLEST MOTOR TEST - TM4C123 + BTS7960
// Only ONE signal wire from Tiva: PB6 -> RPWM
// Motor runs 3 s (GREEN LED), stops 2 s (RED LED), forever. Full speed, no PWM.

#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"

int main(void)
{
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_XTAL_16MHZ | SYSCTL_OSC_MAIN);     // 80 MHz

    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOF);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB)) {}
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOF)) {}

    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_6);                 // PB6 = RPWM
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_3);    // red, green LED

    while (1)
    {
        GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_6, GPIO_PIN_6);          // motor ON
        GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_3, GPIO_PIN_3);
        SysCtlDelay(80000000 / 3 * 3);                                  // 3 s

        GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_6, 0);                   // motor OFF
        GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_3, GPIO_PIN_1);
        SysCtlDelay(80000000 / 3 * 2);                                  // 2 s
    }
}
