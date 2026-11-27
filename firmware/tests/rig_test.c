//*****************************************************************************
// FURUTA RIG TEST - checks the assembled rig, human-readable output (no CSV)
//
// Wiring (same as v2.5):
//   PB6 = RPWM  PB7 = LPWM  PE3 = R_EN  PE4 = L_EN
//   Arm AS5600      : SCL PB2, SDA PB3 (I2C0)
//   Pendulum AS5600 : SCL PA6, SDA PA7 (I2C1)
//   PuTTY: COM39, 115200
//
// On reset it checks both sensors and magnets, then shows both angles live.
// Keys:
//   Z = zero both angles here (arm centred, pendulum hanging still)
//   M = motor test: arm turns ~30 deg forward at 25 % duty, brakes,
//       then ~30 deg back. Checks the direction of the counts.
//   C = check sensors/magnets again
//   L = live angle display on/off
//*****************************************************************************

#include <stdint.h>
#include <stdbool.h>

#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/uart.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/pwm.h"
#include "driverlib/i2c.h"

#define SYS_CLOCK_HZ    80000000UL
#define PWM_LOAD        (SYS_CLOCK_HZ / 20000UL)     // 20 kHz
#define R_EN            GPIO_PIN_3                   // PE3
#define L_EN            GPIO_PIN_4                   // PE4

#define AS5600_ADDR     0x36
#define I2C_TIMEOUT     5000UL
#define I2C_HALF_US     133UL

#define TEST_DUTY_PM    250L        // 25 % (breakaway on the bare motor was ~14 %)
#define TEST_MOVE       341L        // 30 deg in counts
#define TEST_TIMEOUT_MS 1500UL

typedef struct
{
    const char *name;
    uint32_t i2c, periph, port, sclPin, sdaPin, sclCfg, sdaCfg;
    const char *pins;
    bool     ok;
    uint32_t prev;
    int32_t  counts;
} Enc;

static Enc arm  = { "ARM ", I2C0_BASE, SYSCTL_PERIPH_I2C0, GPIO_PORTB_BASE,
                    GPIO_PIN_2, GPIO_PIN_3, GPIO_PB2_I2C0SCL, GPIO_PB3_I2C0SDA,
                    "SCL->PB2, SDA->PB3" };
static Enc pend = { "PEND", I2C1_BASE, SYSCTL_PERIPH_I2C1, GPIO_PORTA_BASE,
                    GPIO_PIN_6, GPIO_PIN_7, GPIO_PA6_I2C1SCL, GPIO_PA7_I2C1SDA,
                    "SCL->PA6, SDA->PA7" };

static char line[256];

// ---------------- output ----------------
static void Print(const char *s)
{
    while (*s)
    {
        UARTCharPut(UART0_BASE, *s++);
    }
}

static char *PutStr(char *p, const char *s)
{
    while (*s) { *p++ = *s++; }
    return p;
}

static char *PutU32(char *p, uint32_t v)
{
    char t[10];
    int n = 0;
    do { t[n++] = (char)('0' + (v % 10UL)); v /= 10UL; } while (v);
    while (n) { *p++ = t[--n]; }
    return p;
}

// counts -> "+123.4"
static char *PutDeg(char *p, int32_t counts)
{
    int32_t d10 = (int32_t)(((int64_t)counts * 3600LL) / 4096LL);
    uint32_t a = (uint32_t)((d10 < 0) ? -d10 : d10);

    *p++ = (d10 < 0) ? '-' : '+';
    p = PutU32(p, a / 10UL);
    *p++ = '.';
    *p++ = (char)('0' + (a % 10UL));
    return p;
}

static void PrintLine(char *p)
{
    *p++ = '\r'; *p++ = '\n'; *p = '\0';
    Print(line);
}

// ---------------- setup helpers ----------------
static void EnablePeriph(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p)) { }
}

static void I2CPins(Enc *e)
{
    GPIOPinConfigure(e->sclCfg);
    GPIOPinConfigure(e->sdaCfg);
    GPIOPinTypeI2CSCL(e->port, e->sclPin);
    GPIOPinTypeI2C(e->port, e->sdaPin);
    I2CMasterInitExpClk(e->i2c, SYS_CLOCK_HZ, false);       // 100 kHz
}

static void I2CRecover(Enc *e)
{
    uint32_t k;

    GPIOPinTypeGPIOInput(e->port, e->sdaPin);
    GPIOPinTypeGPIOOutputOD(e->port, e->sclPin);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);
    SysCtlDelay(I2C_HALF_US);
    for (k = 0; k < 9UL; k++)
    {
        if (GPIOPinRead(e->port, e->sdaPin)) break;
        GPIOPinWrite(e->port, e->sclPin, 0);            SysCtlDelay(I2C_HALF_US);
        GPIOPinWrite(e->port, e->sclPin, e->sclPin);    SysCtlDelay(I2C_HALF_US);
    }
    GPIOPinTypeGPIOOutputOD(e->port, e->sdaPin);
    GPIOPinWrite(e->port, e->sclPin, 0);                SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, 0);                SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);        SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, e->sdaPin);        SysCtlDelay(I2C_HALF_US);
    I2CPins(e);
}

static bool WaitDone(uint32_t b)
{
    uint32_t t = 0;
    SysCtlDelay(20);
    while (I2CMasterBusy(b))
    {
        if (++t > I2C_TIMEOUT) return false;
    }
    return (I2CMasterErr(b) == I2C_MASTER_ERR_NONE);
}

static bool AS5600Read(Enc *e, uint8_t reg, uint8_t *buf, uint32_t n)
{
    uint32_t b = e->i2c;
    uint32_t i;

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

// Read + unwrap. On failure: one bus recovery, angle held.
static bool EncTick(Enc *e)
{
    uint32_t raw;
    int32_t step;

    if (!ReadRaw(e, &raw))
    {
        e->ok = false;
        I2CRecover(e);
        return false;
    }
    if (!e->ok)                 // just came back: re-sync, don't jump
    {
        e->prev = raw;
        e->ok = true;
    }
    step = (int32_t)raw - (int32_t)e->prev;
    if (step > 2048L)       step -= 4096L;
    else if (step < -2048L) step += 4096L;
    e->counts += step;
    e->prev = raw;
    return true;
}

// ---------------- 1 ms tick (Timer0, polled) ----------------
static void WaitTick(void)
{
    while (!(TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT)) { }
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
}

// ---------------- motor ----------------
static void MotorRun(int8_t dir, int32_t pm)
{
    uint32_t w = (PWM_LOAD * (uint32_t)pm) / 1000UL;

    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
    if (dir > 0)
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_1_BIT, false);
        PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, w);
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, true);
    }
    else
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, false);
        PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, w);
        PWMOutputState(PWM0_BASE, PWM_OUT_1_BIT, true);
    }
}

static void MotorBrake(void)
{
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);   // both low sides on
}

static void MotorOff(void)
{
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);
}

// ---------------- checks ----------------
static bool CheckSensor(Enc *e)
{
    uint8_t st, agc;
    uint32_t raw;
    char *p = line;
    bool pass;

    p = PutStr(p, e->name);
    p = PutStr(p, " sensor: ");

    if (!AS5600Read(e, 0x0B, &st, 1UL) || !AS5600Read(e, 0x1A, &agc, 1UL) ||
        !ReadRaw(e, &raw))
    {
        I2CRecover(e);
        p = PutStr(p, "FAIL - no reply. Check ");
        p = PutStr(p, e->pins);
        p = PutStr(p, ", 3.3V, GND");
        PrintLine(p);
        e->ok = false;
        return false;
    }

    p = PutStr(p, "I2C OK | MD=");  p = PutU32(p, (st >> 5) & 1U);
    p = PutStr(p, " ML=");          p = PutU32(p, (st >> 4) & 1U);
    p = PutStr(p, " MH=");          p = PutU32(p, (st >> 3) & 1U);
    p = PutStr(p, " agc=");         p = PutU32(p, agc);

    pass = (((st >> 5) & 1U) == 1U) && (((st >> 4) & 1U) == 0U) &&
           (((st >> 3) & 1U) == 0U);

    p = PutStr(p, " (aim ~64)");

    if (pass && (agc >= 120U))           p = PutStr(p, "  -> PASS but AGC near max: magnet too far / off-centre, or VDD3V3 low (bridge chip pin 1-2)");
    else if (pass && (agc <= 8U))        p = PutStr(p, "  -> PASS but AGC near min: magnet very close");
    else if (pass)                       p = PutStr(p, "  -> PASS");
    else if (((st >> 5) & 1U) == 0U)     p = PutStr(p, "  -> FAIL: no magnet detected");
    else if ((st >> 4) & 1U)             p = PutStr(p, "  -> FAIL: magnet too FAR / weak (aim ~1 mm)");
    else                                 p = PutStr(p, "  -> FAIL: magnet too CLOSE / strong");
    PrintLine(p);

    if (!e->ok)
    {
        e->prev = raw;
        e->ok = true;
    }
    return pass;
}

// Drive one way until the arm has moved TEST_MOVE counts or timeout,
// brake, let it settle. Returns arm movement in counts.
static int32_t MoveArm(int8_t dir, int32_t *pendMax, bool *lost)
{
    int32_t a0 = arm.counts;
    int32_t p0 = pend.counts;
    int32_t d;
    uint32_t t;

    *pendMax = 0;
    *lost = false;

    MotorRun(dir, TEST_DUTY_PM);
    for (t = 0; t < TEST_TIMEOUT_MS; t++)
    {
        WaitTick();
        if (!EncTick(&arm))
        {
            *lost = true;
            break;
        }
        EncTick(&pend);
        d = pend.counts - p0; if (d < 0) d = -d;
        if (d > *pendMax) *pendMax = d;
        d = arm.counts - a0;  if (d < 0) d = -d;
        if (d >= TEST_MOVE) break;
    }
    MotorBrake();

    for (t = 0; t < 700UL; t++)          // 0.7 s braked, keep tracking
    {
        WaitTick();
        EncTick(&arm);
        EncTick(&pend);
        d = pend.counts - p0; if (d < 0) d = -d;
        if (d > *pendMax) *pendMax = d;
    }
    MotorOff();
    return arm.counts - a0;
}

static void ReportMove(const char *label, int32_t moved, int32_t pendMax, bool lost)
{
    char *p = line;
    p = PutStr(p, label);
    p = PutStr(p, " arm moved ");   p = PutDeg(p, moved);
    p = PutStr(p, " deg, pendulum swung up to ");
    p = PutDeg(p, pendMax);
    p = PutStr(p, " deg");
    if (lost) p = PutStr(p, "  !! ARM SENSOR LOST during move");
    PrintLine(p);
}

static void MotorTest(void)
{
    int32_t fwd, rev, pmF, pmR;
    bool lostF, lostR;

    if (!arm.ok)
    {
        Print("MOTOR TEST refused: arm sensor not working (can't watch the angle)\r\n");
        return;
    }

    Print("\r\nMOTOR TEST: 25 % duty, ~30 deg forward, brake, ~30 deg back...\r\n");
    fwd = MoveArm(1, &pmF, &lostF);
    ReportMove("  FORWARD:", fwd, pmF, lostF);
    rev = MoveArm(-1, &pmR, &lostR);
    ReportMove("  REVERSE:", rev, pmR, lostR);

    if (lostF || lostR)
    {
        Print("  RESULT: FAIL - arm I2C dropped while the motor ran (noise: twist SCL/SDA with GND, keep away from motor wires)\r\n");
    }
    else if ((fwd > -20L) && (fwd < 20L) && (rev > -20L) && (rev < 20L))
    {
        Print("  RESULT: FAIL - arm did not move. Check 12 V, B+/B-, M+/M-, EN on PE3/PE4, LPWM on PB7\r\n");
    }
    else if ((fwd > -20L) && (fwd < 20L))
    {
        Print("  RESULT: FAIL - FORWARD does nothing: check RPWM->PB6\r\n");
    }
    else if ((rev > -20L) && (rev < 20L))
    {
        Print("  RESULT: FAIL - REVERSE does nothing: check LPWM->PB7 (not GND)\r\n");
    }
    else if (fwd > 0)
    {
        Print("  RESULT: PASS - forward makes arm counts go UP, reverse DOWN\r\n");
    }
    else
    {
        Print("  RESULT: WORKS, but forward makes arm counts go DOWN.\r\n");
        Print("          Fix: swap motor wires M+/M- (or move arm AS5600 DIR to 3.3 V)\r\n");
    }
    if ((pmF < 3L) && (pmR < 3L))
    {
        Print("  NOTE: pendulum angle did not change at all - is the pendulum sensor/magnet OK?\r\n");
    }
    Print("\r\n");
}

static void Help(void)
{
    Print("Keys: Z zero | M motor test | C check sensors | L live angles on/off\r\n");
}

// ---------------- main ----------------
int main(void)
{
    bool live = true;
    uint32_t tick = 0;
    char *p;

    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);     // 80 MHz

    // On-board LED: BLUE = starting up, then GREEN blinks 1x per second = running
    EnablePeriph(SYSCTL_PERIPH_GPIOF);
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_PIN_2);

    EnablePeriph(SYSCTL_PERIPH_GPIOA);
    EnablePeriph(SYSCTL_PERIPH_GPIOB);
    EnablePeriph(SYSCTL_PERIPH_GPIOE);
    EnablePeriph(SYSCTL_PERIPH_UART0);
    EnablePeriph(SYSCTL_PERIPH_PWM0);
    EnablePeriph(SYSCTL_PERIPH_TIMER0);
    EnablePeriph(arm.periph);
    EnablePeriph(pend.periph);

    // UART0
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, SYS_CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);

    // Motor: PWM on PB6/PB7, enables on PE3/PE4, start OFF
    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);
    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinConfigure(GPIO_PB7_M0PWM1);
    GPIOPinTypePWM(GPIO_PORTB_BASE, GPIO_PIN_6 | GPIO_PIN_7);
    PWMGenConfigure(PWM0_BASE, PWM_GEN_0, PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, PWM_LOAD);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, 1);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    PWMGenEnable(PWM0_BASE, PWM_GEN_0);
    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, R_EN | L_EN);
    MotorOff();

    // Encoders
    I2CPins(&arm);   I2CRecover(&arm);
    I2CPins(&pend);  I2CRecover(&pend);

    // 1 ms tick
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, (SYS_CLOCK_HZ / 1000UL) - 1UL);
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER0_BASE, TIMER_A);

    Print("\r\n\r\n===== FURUTA RIG TEST =====\r\n");
    CheckSensor(&arm);
    CheckSensor(&pend);
    Print("Angles are from power-up. Centre the arm, let the pendulum hang, press Z.\r\n");
    Print("Turn each part by hand: arm half turn = +-180, pendulum upright = +-180.\r\n");
    Help();

    while (1)
    {
        WaitTick();
        tick++;
        EncTick(&arm);
        EncTick(&pend);

        if ((tick % 500UL) == 0UL)                // heartbeat: green blinks
        {
            GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3,
                         ((tick / 500UL) & 1UL) ? GPIO_PIN_3 : 0);
        }

        if (UARTCharsAvail(UART0_BASE))
        {
            char c = (char)UARTCharGetNonBlocking(UART0_BASE);
            Print("\r\n");
            switch (c)
            {
            case 'Z': case 'z':
                arm.counts = 0; pend.counts = 0;
                Print("ZERO set (arm and pendulum)\r\n");
                break;
            case 'M': case 'm':
                MotorTest();
                break;
            case 'C': case 'c':
                CheckSensor(&arm);
                CheckSensor(&pend);
                break;
            case 'L': case 'l':
                live = !live;
                Print(live ? "live ON\r\n" : "live OFF\r\n");
                break;
            default:
                Help();
                break;
            }
        }

        if (live && ((tick % 200UL) == 0UL))     // 5 updates per second
        {
            p = line;
            *p++ = '\r';
            p = PutStr(p, "ARM ");
            p = arm.ok ? PutDeg(p, arm.counts) : PutStr(p, " --LOST--");
            p = PutStr(p, " deg    PEND ");
            p = pend.ok ? PutDeg(p, pend.counts) : PutStr(p, " --LOST--");
            p = PutStr(p, " deg        ");
            *p = '\0';
            Print(line);
        }
    }
}
