//*****************************************************************************
// FURUTA ENCODER CONNECTION TEST - arm + pendulum AS5600 (no motor)
//
//   Arm      AS5600 : SCL PB2, SDA PB3 (I2C0)
//   Pendulum AS5600 : SCL PA6, SDA PA7 (I2C1)
//   Both            : VCC 3V3 (>= 3.0 V at the sensor), GND, DIR -> GND
//   PuTTY COM39 115200. The motor driver is kept DISABLED (PE3/PE4 low).
//
// For each sensor it checks, in this order:
//   1. LINES  : SCL and SDA read with the Tiva's weak pull-DOWN on. A line
//               that reads HIGH has a working pull-up through an intact wire
//               to a powered sensor. LOW = wire open, sensor unpowered,
//               line shorted, or the chip holding it down.
//   2. I2C    : does the chip answer at 0x36?
//   3. MAGNET : MD / ML / MH and AGC (aim ~64 in 3.3 V mode)
//   4. LIVE   : angle in degrees + % of good reads, 5 times a second
//
// Keys: C check again | Z zero angles | L live on/off | R reset counters
// LED : green = both sensors answering, red = at least one failing
//*****************************************************************************

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/uart.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/i2c.h"

#define SYS_CLOCK_HZ    80000000UL
#define AS5600_ADDR     0x36
#define I2C_TIMEOUT     5000UL
#define I2C_HALF_US     133UL

typedef struct
{
    const char *name;
    uint32_t i2c, periph, port, sclPin, sdaPin, sclCfg, sdaCfg;
    const char *sclName, *sdaName;
    bool     ok;
    uint32_t prev;
    int32_t  counts;
    uint32_t good, tries;           // this 200 ms window
    uint32_t totalFail, drops, failRun;
} Enc;

static Enc arm  = { "ARM ", I2C0_BASE, SYSCTL_PERIPH_I2C0, GPIO_PORTB_BASE,
                    GPIO_PIN_2, GPIO_PIN_3, GPIO_PB2_I2C0SCL, GPIO_PB3_I2C0SDA,
                    "PB2", "PB3" };
static Enc pend = { "PEND", I2C1_BASE, SYSCTL_PERIPH_I2C1, GPIO_PORTA_BASE,
                    GPIO_PIN_6, GPIO_PIN_7, GPIO_PA6_I2C1SCL, GPIO_PA7_I2C1SDA,
                    "PA6", "PA7" };

static char line[256];

// ---------------- output ----------------
static void Print(const char *s) { while (*s) UARTCharPut(UART0_BASE, *s++); }
static char *PutStr(char *p, const char *s) { while (*s) *p++ = *s++; return p; }
static char *PutU32(char *p, uint32_t v)
{
    char t[10]; int n = 0;
    do { t[n++] = (char)('0' + (v % 10UL)); v /= 10UL; } while (v);
    while (n) *p++ = t[--n];
    return p;
}
static char *PutDeg(char *p, int32_t counts)
{
    int32_t d10 = (int32_t)(((int64_t)counts * 3600LL) / 4096LL);
    uint32_t a = (uint32_t)((d10 < 0) ? -d10 : d10);
    *p++ = (d10 < 0) ? '-' : '+';
    p = PutU32(p, a / 10UL); *p++ = '.'; *p++ = (char)('0' + (a % 10UL));
    return p;
}
static void PrintLine(char *p) { *p++ = '\r'; *p++ = '\n'; *p = '\0'; Print(line); }

static void EnablePeriph(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p)) { }
}

// ---------------- I2C ----------------
static void I2CPins(Enc *e)
{
    GPIOPinConfigure(e->sclCfg);
    GPIOPinConfigure(e->sdaCfg);
    GPIOPinTypeI2CSCL(e->port, e->sclPin);      // also clears any pull-down
    GPIOPinTypeI2C(e->port, e->sdaPin);
    I2CMasterInitExpClk(e->i2c, SYS_CLOCK_HZ, false);       // 100 kHz
}

static void I2CRecover(Enc *e)
{
    uint32_t k;
    GPIOPinTypeGPIOInput(e->port, e->sdaPin);
    GPIOPinTypeGPIOOutputOD(e->port, e->sclPin);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);  SysCtlDelay(I2C_HALF_US);
    for (k = 0; k < 9UL; k++)
    {
        if (GPIOPinRead(e->port, e->sdaPin)) break;
        GPIOPinWrite(e->port, e->sclPin, 0);          SysCtlDelay(I2C_HALF_US);
        GPIOPinWrite(e->port, e->sclPin, e->sclPin);  SysCtlDelay(I2C_HALF_US);
    }
    GPIOPinTypeGPIOOutputOD(e->port, e->sdaPin);
    GPIOPinWrite(e->port, e->sclPin, 0);              SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, 0);              SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);      SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, e->sdaPin);      SysCtlDelay(I2C_HALF_US);
    I2CPins(e);
}

static bool WaitDone(uint32_t b)
{
    uint32_t t = 0;
    SysCtlDelay(20);
    while (I2CMasterBusy(b)) { if (++t > I2C_TIMEOUT) return false; }
    return (I2CMasterErr(b) == I2C_MASTER_ERR_NONE);
}

static bool AS5600Read(Enc *e, uint8_t reg, uint8_t *buf, uint32_t n)
{
    uint32_t b = e->i2c, i;
    I2CMasterSlaveAddrSet(b, AS5600_ADDR, false);
    I2CMasterDataPut(b, reg);
    I2CMasterControl(b, I2C_MASTER_CMD_BURST_SEND_START);
    if (!WaitDone(b))
    {
        I2CMasterControl(b, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        WaitDone(b);
        return false;
    }
    I2CMasterSlaveAddrSet(b, AS5600_ADDR, true);
    if (n == 1UL)
    {
        I2CMasterControl(b, I2C_MASTER_CMD_SINGLE_RECEIVE);
        if (!WaitDone(b)) return false;
        buf[0] = (uint8_t)I2CMasterDataGet(b);
        return true;
    }
    I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_START);
    for (i = 0; i < n; i++)
    {
        if (!WaitDone(b))
        {
            I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_ERROR_STOP);
            WaitDone(b);
            return false;
        }
        buf[i] = (uint8_t)I2CMasterDataGet(b);
        if ((i + 2UL) < n)       I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_CONT);
        else if ((i + 2UL) == n) I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
    }
    return true;
}

static bool ReadRaw(Enc *e, uint32_t *raw)
{
    uint8_t b[2];
    if (!AS5600Read(e, 0x0C, b, 2UL)) return false;
    *raw = (((uint32_t)b[0] << 8) | b[1]) & 0x0FFFUL;
    return true;
}

// ---------------- 1. line check (weak pull-down on, see if a pull-up wins) ---
static void LineCheck(Enc *e, bool *sclHigh, bool *sdaHigh)
{
    GPIOPinTypeGPIOInput(e->port, e->sclPin | e->sdaPin);
    GPIOPadConfigSet(e->port, e->sclPin | e->sdaPin, GPIO_STRENGTH_2MA, GPIO_PIN_TYPE_STD_WPD);
    SysCtlDelay(SYS_CLOCK_HZ / 3UL / 500UL);           // ~2 ms to settle
    *sclHigh = (GPIOPinRead(e->port, e->sclPin) != 0);
    *sdaHigh = (GPIOPinRead(e->port, e->sdaPin) != 0);
    I2CPins(e);                                         // back to I2C, pull-down off
}

// ---------------- full check of one sensor ----------------
static bool CheckSensor(Enc *e)
{
    bool scl, sda;
    uint8_t st, agc, mg[2];
    uint32_t raw, mag;
    char *p;

    LineCheck(e, &scl, &sda);
    if (!scl || !sda)
    {
        // a stuck chip can hold SDA low: try a bus recovery, then look again
        I2CRecover(e);
        LineCheck(e, &scl, &sda);
    }

    p = line;
    p = PutStr(p, e->name);
    p = PutStr(p, " lines: SCL(");  p = PutStr(p, e->sclName);
    p = PutStr(p, scl ? ")=HIGH ok" : ")=LOW !!");
    p = PutStr(p, "  SDA(");        p = PutStr(p, e->sdaName);
    p = PutStr(p, sda ? ")=HIGH ok" : ")=LOW !!");
    PrintLine(p);

    if (!scl && !sda)
    {
        Print("      -> both LOW: sensor not powered (VCC>=3.0V? GND?) or no pull-ups on the board\r\n");
    }
    else if (!scl)
    {
        p = PutStr(line, "      -> SCL LOW: SCL wire open / bad contact between sensor SCL and ");
        p = PutStr(p, e->sclName);
        p = PutStr(p, ", or shorted to GND");
        PrintLine(p);
    }
    else if (!sda)
    {
        p = PutStr(line, "      -> SDA LOW: SDA wire open / bad contact to ");
        p = PutStr(p, e->sdaName);
        p = PutStr(p, ", or chip holding SDA (unplug its VCC 5 s), or SDA pin damaged");
        PrintLine(p);
    }

    if (!AS5600Read(e, 0x0B, &st, 1UL) || !AS5600Read(e, 0x1A, &agc, 1UL) ||
        !AS5600Read(e, 0x1B, mg, 2UL) || !ReadRaw(e, &raw))
    {
        I2CRecover(e);
        p = PutStr(line, e->name);
        p = PutStr(p, " I2C : NO REPLY at 0x36");
        if (scl && sda) p = PutStr(p, "  -> lines OK, so: SDA/SCL swapped? VCC < 3.0 V? wrong pins?");
        PrintLine(p);
        e->ok = false;
        return false;
    }

    mag = (((uint32_t)mg[0] << 8) | mg[1]) & 0x0FFFUL;
    p = PutStr(line, e->name);
    p = PutStr(p, " I2C : OK | MD=");  p = PutU32(p, (st >> 5) & 1U);
    p = PutStr(p, " ML=");             p = PutU32(p, (st >> 4) & 1U);
    p = PutStr(p, " MH=");             p = PutU32(p, (st >> 3) & 1U);
    p = PutStr(p, " agc=");            p = PutU32(p, agc);
    p = PutStr(p, " mag=");            p = PutU32(p, mag);
    p = PutStr(p, " raw=");            p = PutU32(p, raw);
    if (((st >> 5) & 1U) == 0U)        p = PutStr(p, "  -> MAGNET: none detected");
    else if ((st >> 4) & 1U)           p = PutStr(p, "  -> MAGNET: too far/weak");
    else if ((st >> 3) & 1U)           p = PutStr(p, "  -> MAGNET: too close/strong");
    else if (agc >= 120U)              p = PutStr(p, "  -> MAGNET: OK but weak (agc near max)");
    else                               p = PutStr(p, "  -> MAGNET: OK");
    PrintLine(p);

    if (!e->ok) { e->prev = raw; e->ok = true; }
    return true;
}

static void CheckAll(void)
{
    bool a, b;
    Print("\r\n----- ENCODER CONNECTION CHECK -----\r\n");
    a = CheckSensor(&arm);
    b = CheckSensor(&pend);
    Print(a && b ? "RESULT: both encoders answering\r\n"
                 : "RESULT: FAIL - fix the line marked !! / NO REPLY above, then press C\r\n");
    Print("------------------------------------\r\n");
}

// ---------------- live read ----------------
static void EncTick(Enc *e)
{
    uint32_t raw;
    int32_t step;

    e->tries++;
    if (!ReadRaw(e, &raw))
    {
        e->totalFail++;
        e->failRun++;
        if (e->failRun == 2UL) e->drops++;
        if ((e->failRun % 5UL) == 0UL) I2CRecover(e);
        e->ok = false;
        return;
    }
    e->good++;
    e->failRun = 0;
    if (!e->ok) { e->prev = raw; e->ok = true; }
    step = (int32_t)raw - (int32_t)e->prev;
    if (step > 2048L) step -= 4096L; else if (step < -2048L) step += 4096L;
    e->counts += step;
    e->prev = raw;
}

static char *PutLive(char *p, Enc *e)
{
    uint32_t pct = (e->tries != 0UL) ? (100UL * e->good) / e->tries : 0UL;
    p = PutStr(p, e->name); p = PutStr(p, " ");
    p = e->ok ? PutDeg(p, e->counts) : PutStr(p, "--LOST--");
    p = PutStr(p, " deg ok="); p = PutU32(p, pct);
    p = PutStr(p, "% drops="); p = PutU32(p, e->drops);
    p = PutStr(p, "   ");
    e->good = 0; e->tries = 0;
    return p;
}

int main(void)
{
    bool live = true;
    uint32_t tick = 0;
    char *p;

    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL | SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);

    EnablePeriph(SYSCTL_PERIPH_GPIOA);
    EnablePeriph(SYSCTL_PERIPH_GPIOB);
    EnablePeriph(SYSCTL_PERIPH_GPIOE);
    EnablePeriph(SYSCTL_PERIPH_GPIOF);
    EnablePeriph(SYSCTL_PERIPH_UART0);
    EnablePeriph(SYSCTL_PERIPH_TIMER0);
    EnablePeriph(arm.periph);
    EnablePeriph(pend.periph);

    // keep the motor driver disabled
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, GPIO_PIN_3 | GPIO_PIN_4);
    GPIOPinWrite(GPIO_PORTE_BASE, GPIO_PIN_3 | GPIO_PIN_4, 0);
    GPIOPinTypeGPIOOutput(GPIO_PORTB_BASE, GPIO_PIN_6 | GPIO_PIN_7);
    GPIOPinWrite(GPIO_PORTB_BASE, GPIO_PIN_6 | GPIO_PIN_7, 0);

    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_PIN_2);

    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, SYS_CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);

    I2CPins(&arm);  I2CRecover(&arm);
    I2CPins(&pend); I2CRecover(&pend);

    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, (SYS_CLOCK_HZ / 1000UL) - 1UL);
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER0_BASE, TIMER_A);

    Print("\r\n\r\n===== FURUTA ENCODER CONNECTION TEST =====\r\n");
    Print("Arm: SCL PB2 SDA PB3 | Pendulum: SCL PA6 SDA PA7 | motor disabled\r\n");
    CheckAll();
    Print("Keys: C check again | Z zero | L live on/off | R reset counters\r\n");

    while (1)
    {
        while (!(TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT)) { }
        TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
        tick++;

        if (tick & 1UL) EncTick(&arm); else EncTick(&pend);   // each at 500 Hz

        if ((tick % 200UL) == 0UL)
        {
            GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3,
                         (arm.ok && pend.ok) ? GPIO_PIN_3 : GPIO_PIN_1);
            if (live)
            {
                p = line; *p++ = '\r';
                p = PutLive(p, &arm);
                p = PutLive(p, &pend);
                *p = '\0';
                Print(line);
            }
            else
            {
                arm.good = arm.tries = pend.good = pend.tries = 0;
            }
        }

        if (UARTCharsAvail(UART0_BASE))
        {
            char c = (char)UARTCharGetNonBlocking(UART0_BASE);
            Print("\r\n");
            switch (c)
            {
            case 'C': case 'c': CheckAll(); break;
            case 'Z': case 'z': arm.counts = 0; pend.counts = 0; Print("ZERO set\r\n"); break;
            case 'L': case 'l': live = !live; Print(live ? "live ON\r\n" : "live OFF\r\n"); break;
            case 'R': case 'r':
                arm.drops = pend.drops = 0; arm.totalFail = pend.totalFail = 0;
                Print("counters reset\r\n");
                break;
            default:
                Print("Keys: C check again | Z zero | L live on/off | R reset counters\r\n");
                break;
            }
        }
    }
}
