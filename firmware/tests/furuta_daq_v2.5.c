//*****************************************************************************
// Furuta pendulum DAQ (v2.5)
//
// v2.5: second AS5600 for the PENDULUM on I2C1 (PA6 = SCL, PA7 = SDA).
//       Both sensors are read every 1 ms IN PARALLEL (two separate I2C
//       peripherals, 100 kHz each, ~0.5 ms total), each with its own
//       auto-recovery and "# I2C LOST/BACK <arm|pend>" log lines.
//       If a sensor is missing it is retried every 0.5 s, so the arm keeps
//       its exact 1 kHz timing.
//       ARM SOFT LIMIT (default ON, +-180 deg from the Z position): the motor
//       is BRAKED and "# ARM LIMIT" is printed so the pendulum wires cannot
//       wind up. You can still drive back towards zero. K toggles the limit.
//       B = brake (S still = coast). Analog PE2 reading removed (pin dead).
//
// v2.4: I2C at 100 kHz, timeouts, bus recovery (9 SCL pulses + STOP).
// v2.3: angle read over I2C instead of the dead analog OUT.
//
// TM4C123GH6PM Tiva LaunchPad | TivaWare driverlib | Code Composer Studio
//
// PINS:
//   PB6 = RPWM (M0PWM0, 20 kHz)     PB7 = LPWM (M0PWM1, 20 kHz)
//   PE3 = R_EN                      PE4 = L_EN
//   PB2 = I2C0 SCL, PB3 = I2C0 SDA  -> ARM AS5600 (on the motor shaft)
//   PA6 = I2C1 SCL, PA7 = I2C1 SDA  -> PENDULUM AS5600
//   PA0/PA1 = UART0 (LaunchPad USB virtual COM port, 115200)
//
// CSV columns (100 Hz):
//   trial, t_ms, raw, counts, omega_mrad_s, duty_pm, p_raw, p_counts, p_omega_mrad_s
//   raw/counts/omega   = arm      (4096 counts = 1 rev, 0 at last Z)
//   p_raw/p_counts/... = pendulum (press Z with the pendulum hanging still:
//                        down = 0, upright = +-2048)
//*****************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/uart.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/pwm.h"
#include "driverlib/i2c.h"

// ---------------- AS5600 ----------------
#define AS5600_ADDR       0x36
#define I2C_TIMEOUT       5000UL    // ~1 ms worst case per wait
#define I2C_RECOVER_EVERY 5UL       // failed reads in a row before a bus reset
#define I2C_GIVEUP        200UL     // 200 ms of failures -> "absent", slow retry
#define I2C_PROBE_MS      500UL     // retry period for an absent sensor
#define I2C_HALF_US       133UL     // SysCtlDelay(133) = ~5 us at 80 MHz

// ---------------- Motor pins ----------------
#define RPWM_PIN        GPIO_PIN_6      // PB6
#define LPWM_PIN        GPIO_PIN_7      // PB7
#define R_EN            GPIO_PIN_3      // PE3
#define L_EN            GPIO_PIN_4      // PE4

// ---------------- Timing ----------------
#define SYS_CLOCK_HZ    80000000UL
#define SAMPLE_HZ       1000UL
#define LOG_DIV         10UL            // 1 kHz / 10 = 100 Hz log rate
#define PWM_HZ          20000UL
#define PWM_LOAD        (SYS_CLOCK_HZ / PWM_HZ)   // 4000 counts

// ---------------- Encoder ----------------
#define COUNTS_PER_REV  4096L
#define HALF_REV        2048L
#define VEL_WIN         20UL    // velocity window in samples (20 ms)
#define HIST_LEN        32UL    // power of two, larger than VEL_WIN

// ---------------- Arm soft limit ----------------
#define ARM_LIMIT       2048L   // counts from Z (2048 = 180 deg)

// ---------------- Breakaway test ----------------
#define BREAK_STEP_MS   50UL
#define BREAK_MOVE      8L
#define BREAK_MAX_PM    600L

#define TX_BUF_SIZE     2048UL  // power of two

#define ABS32(x)        (((x) < 0) ? -(x) : (x))

// ---------------- One AS5600 on its own I2C bus ----------------
typedef struct
{
    const char *name;
    uint32_t i2c;           // I2C module base
    uint32_t periph;        // SYSCTL_PERIPH_I2Cx
    uint32_t port;          // GPIO port base
    uint32_t sclPin;
    uint32_t sdaPin;
    uint32_t sclCfg;        // GPIOPinConfigure values
    uint32_t sdaCfg;

    bool     present;       // answering; if false, probed every 0.5 s
    bool     ok;            // result of this tick's read
    uint32_t newRaw;        // value read this tick
    uint32_t raw;           // last good raw angle 0..4095
    uint32_t prev;          // last raw used for unwrapping
    uint32_t errors;
    uint32_t failRun;
    uint32_t recoveries;
    uint32_t dropouts;
    int32_t  unwrapped;
    int32_t  omega;         // mrad/s over VEL_WIN
    int32_t  hist[HIST_LEN];
    uint32_t histIdx;
} Enc;

static Enc arm  = { "arm",  I2C0_BASE, SYSCTL_PERIPH_I2C0, GPIO_PORTB_BASE,
                    GPIO_PIN_2, GPIO_PIN_3, GPIO_PB2_I2C0SCL, GPIO_PB3_I2C0SDA };
static Enc pend = { "pend", I2C1_BASE, SYSCTL_PERIPH_I2C1, GPIO_PORTA_BASE,
                    GPIO_PIN_6, GPIO_PIN_7, GPIO_PA6_I2C1SCL, GPIO_PA7_I2C1SDA };

#define NENC 2
static Enc *const encs[NENC] = { &arm, &pend };

// ---------------- State ----------------
static uint32_t sampleCount = 0;

static int32_t  dutyPm = 1000;
static int8_t   motorDir = 0;       // +1 forward, -1 reverse, 0 stopped

static bool     breakActive = false;
static int8_t   breakDir = 0;
static int32_t  breakPm = 0;
static int32_t  breakStart = 0;
static uint32_t breakTick = 0;

static bool     limitOn = true;

static uint32_t trial = 0;
static uint32_t logMode = 1;        // 0 off, 1 auto, 2 always
static uint32_t tailTicks = 0;

static uint32_t overruns = 0;
static uint32_t txDropped = 0;

static char     txBuf[TX_BUF_SIZE];
static uint32_t txHead = 0;
static uint32_t txTail = 0;
static char     msg[160];

static bool     watchI2C = false;

// =============================================
// UART
// =============================================

static void UARTSendBlocking(const char *s)
{
    while (*s)
    {
        UARTCharPut(UART0_BASE, *s++);
    }
}

static void TxQueue(const char *s)
{
    uint32_t len = (uint32_t)strlen(s);
    uint32_t used = (txHead - txTail) & (TX_BUF_SIZE - 1UL);
    uint32_t freeSpace = TX_BUF_SIZE - 1UL - used;
    uint32_t i;

    if (len > freeSpace)
    {
        txDropped++;
        return;
    }
    for (i = 0; i < len; i++)
    {
        txBuf[txHead] = s[i];
        txHead = (txHead + 1UL) & (TX_BUF_SIZE - 1UL);
    }
}

static void TxPump(void)
{
    while ((txTail != txHead) && UARTSpaceAvail(UART0_BASE))
    {
        UARTCharPutNonBlocking(UART0_BASE, txBuf[txTail]);
        txTail = (txTail + 1UL) & (TX_BUF_SIZE - 1UL);
    }
}

// =============================================
// TEXT HELPERS
// =============================================

static char *PutStr(char *p, const char *s)
{
    while (*s)
    {
        *p++ = *s++;
    }
    return p;
}

static char *PutU32(char *p, uint32_t v)
{
    char tmp[10];
    int n = 0;

    do
    {
        tmp[n++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    } while (v != 0UL);

    while (n > 0)
    {
        *p++ = tmp[--n];
    }
    return p;
}

static char *PutI32(char *p, int32_t v)
{
    if (v < 0)
    {
        *p++ = '-';
        return PutU32(p, (uint32_t)(-(int64_t)v));
    }
    return PutU32(p, (uint32_t)v);
}

static char *PutEnd(char *p)
{
    *p++ = '\r';
    *p++ = '\n';
    *p = '\0';
    return p;
}

static void TxLabelI32(const char *label, int32_t v)
{
    char *p = msg;
    p = PutStr(p, label);
    p = PutI32(p, v);
    PutEnd(p);
    TxQueue(msg);
}

// "# <what> <name> t=<ms>"
static void TxEncEvent(const char *what, const Enc *e)
{
    char *p = msg;
    p = PutStr(p, what);
    p = PutStr(p, e->name);
    p = PutStr(p, " t=");
    p = PutU32(p, sampleCount);
    PutEnd(p);
    TxQueue(msg);
}

static char *PutHex16(char *p, uint32_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    int s;

    *p++ = '0';
    *p++ = 'x';
    for (s = 12; s >= 0; s -= 4)
    {
        *p++ = hx[(v >> s) & 0xFUL];
    }
    return p;
}

static void EnablePeriph(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p))
    {
    }
}

// =============================================
// AS5600 over I2C (one bus per sensor)
// =============================================

static void I2CPinsToI2C(Enc *e)
{
    GPIOPinConfigure(e->sclCfg);
    GPIOPinConfigure(e->sdaCfg);
    GPIOPinTypeI2CSCL(e->port, e->sclPin);
    GPIOPinTypeI2C(e->port, e->sdaPin);
    I2CMasterInitExpClk(e->i2c, SYS_CLOCK_HZ, false);      // 100 kHz
}

// Clock SCL by hand until the sensor lets go of SDA, then send a STOP
static void I2CBusRecover(Enc *e)
{
    uint32_t k;

    e->recoveries++;

    GPIOPinTypeGPIOInput(e->port, e->sdaPin);
    GPIOPinTypeGPIOOutputOD(e->port, e->sclPin);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);
    SysCtlDelay(I2C_HALF_US);

    for (k = 0; k < 9UL; k++)
    {
        if (GPIOPinRead(e->port, e->sdaPin))
        {
            break;
        }
        GPIOPinWrite(e->port, e->sclPin, 0);
        SysCtlDelay(I2C_HALF_US);
        GPIOPinWrite(e->port, e->sclPin, e->sclPin);
        SysCtlDelay(I2C_HALF_US);
    }

    GPIOPinTypeGPIOOutputOD(e->port, e->sdaPin);
    GPIOPinWrite(e->port, e->sclPin, 0);
    SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, 0);
    SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);
    SysCtlDelay(I2C_HALF_US);
    GPIOPinWrite(e->port, e->sdaPin, e->sdaPin);
    SysCtlDelay(I2C_HALF_US);

    I2CPinsToI2C(e);
}

static void I2C_Init(Enc *e)
{
    EnablePeriph(e->periph);
    I2CPinsToI2C(e);
    I2CBusRecover(e);
    e->recoveries = 0;
}

static bool I2CWaitDone(uint32_t base)
{
    uint32_t t = 0;

    SysCtlDelay(20);
    while (I2CMasterBusy(base))
    {
        if (++t > I2C_TIMEOUT)
        {
            return false;
        }
    }
    return (I2CMasterErr(base) == I2C_MASTER_ERR_NONE);
}

// Blocking random read of n bytes (diagnostics and probing only)
static bool AS5600Read(Enc *e, uint8_t reg, uint8_t *buf, uint32_t n)
{
    uint32_t b = e->i2c;
    uint32_t i;

    I2CMasterSlaveAddrSet(b, AS5600_ADDR, false);
    I2CMasterDataPut(b, reg);
    I2CMasterControl(b, I2C_MASTER_CMD_BURST_SEND_START);
    if (!I2CWaitDone(b))
    {
        I2CMasterControl(b, I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);
        I2CWaitDone(b);
        return false;
    }

    I2CMasterSlaveAddrSet(b, AS5600_ADDR, true);

    if (n == 1UL)
    {
        I2CMasterControl(b, I2C_MASTER_CMD_SINGLE_RECEIVE);
        if (!I2CWaitDone(b))
        {
            return false;
        }
        buf[0] = (uint8_t)I2CMasterDataGet(b);
        return true;
    }

    I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_START);
    for (i = 0; i < n; i++)
    {
        if (!I2CWaitDone(b))
        {
            I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_ERROR_STOP);
            I2CWaitDone(b);
            return false;
        }
        buf[i] = (uint8_t)I2CMasterDataGet(b);

        if ((i + 2UL) < n)
        {
            I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_CONT);
        }
        else if ((i + 2UL) == n)
        {
            I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
        }
    }
    return true;
}

static bool ReadAngleI2C(Enc *e, uint32_t *raw)
{
    uint8_t b[2];

    if (!AS5600Read(e, 0x0C, b, 2UL))
    {
        return false;
    }
    *raw = (((uint32_t)b[0] << 8) | b[1]) & 0x0FFFUL;
    return true;
}

// ---- Parallel read of RAW ANGLE from every present sensor ----
// Each step is started on all buses, then we wait for all of them, so two
// sensors cost the same time as one (~0.5 ms at 100 kHz).
static void WaitAll(uint32_t errStopCmd)
{
    uint32_t t = 0;
    uint32_t k;
    bool busy;

    SysCtlDelay(20);
    do
    {
        busy = false;
        for (k = 0; k < NENC; k++)
        {
            if (encs[k]->ok && I2CMasterBusy(encs[k]->i2c))
            {
                busy = true;
            }
        }
    } while (busy && (++t <= I2C_TIMEOUT));

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        if (e->ok && (I2CMasterBusy(e->i2c) ||
                      (I2CMasterErr(e->i2c) != I2C_MASTER_ERR_NONE)))
        {
            e->ok = false;
            I2CMasterControl(e->i2c, errStopCmd);
        }
    }
}

static void ReadAllAngles(void)
{
    uint8_t hi[NENC];
    uint32_t k;

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        e->ok = e->present;
        if (e->ok)
        {
            I2CMasterSlaveAddrSet(e->i2c, AS5600_ADDR, false);
            I2CMasterDataPut(e->i2c, 0x0C);
            I2CMasterControl(e->i2c, I2C_MASTER_CMD_BURST_SEND_START);
        }
    }
    WaitAll(I2C_MASTER_CMD_BURST_SEND_ERROR_STOP);

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        if (e->ok)
        {
            I2CMasterSlaveAddrSet(e->i2c, AS5600_ADDR, true);
            I2CMasterControl(e->i2c, I2C_MASTER_CMD_BURST_RECEIVE_START);
        }
    }
    WaitAll(I2C_MASTER_CMD_BURST_RECEIVE_ERROR_STOP);

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        if (e->ok)
        {
            hi[k] = (uint8_t)I2CMasterDataGet(e->i2c);
            I2CMasterControl(e->i2c, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
        }
    }
    WaitAll(I2C_MASTER_CMD_BURST_RECEIVE_ERROR_STOP);

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        if (e->ok)
        {
            e->newRaw = (((uint32_t)hi[k] << 8) |
                         (I2CMasterDataGet(e->i2c) & 0xFFUL)) & 0x0FFFUL;
        }
    }
}

static void AS5600Fail(Enc *e)
{
    char *p = msg;
    p = PutStr(p, "# AS5600 ");
    p = PutStr(p, e->name);
    if (I2CMasterBusBusy(e->i2c))
    {
        p = PutStr(p, ": bus held low - check SDA/SCL wiring, pull-ups");
    }
    else
    {
        p = PutStr(p, (e == &arm) ? ": no reply - check SDA->PB3, SCL->PB2, 3.3V, GND"
                                  : ": no reply - check SDA->PA7, SCL->PA6, 3.3V, GND");
    }
    PutEnd(p);
    TxQueue(msg);
}

static void AS5600StatusLine(Enc *e, const char *tag)
{
    uint8_t st[5];      // 0x0B STATUS, 0x0C-0x0D RAW, 0x0E-0x0F ANGLE
    uint8_t ag[3];      // 0x1A AGC, 0x1B-0x1C MAGNITUDE
    char *p = msg;

    if (!AS5600Read(e, 0x0B, st, 5UL) || !AS5600Read(e, 0x1A, ag, 3UL))
    {
        AS5600Fail(e);
        return;
    }

    p = PutStr(p, tag);
    p = PutStr(p, e->name);
    p = PutStr(p, " MD=");    p = PutU32(p, (st[0] >> 5) & 1U);
    p = PutStr(p, " ML=");    p = PutU32(p, (st[0] >> 4) & 1U);
    p = PutStr(p, " MH=");    p = PutU32(p, (st[0] >> 3) & 1U);
    p = PutStr(p, " agc=");   p = PutU32(p, ag[0]);
    p = PutStr(p, " mag=");   p = PutU32(p, (((uint32_t)ag[1] << 8) | ag[2]) & 0x0FFFUL);
    p = PutStr(p, " raw=");   p = PutU32(p, (((uint32_t)st[1] << 8) | st[2]) & 0x0FFFUL);
    p = PutStr(p, " angle="); p = PutU32(p, (((uint32_t)st[3] << 8) | st[4]) & 0x0FFFUL);
    PutEnd(p);
    TxQueue(msg);
}

static void AS5600Dump(Enc *e)
{
    uint8_t c[9];       // 0x00 ZMCO, ZPOS, MPOS, MANG, CONF
    uint32_t conf;
    char *p = msg;

    AS5600StatusLine(e, "# AS5600 ");

    if (!AS5600Read(e, 0x00, c, 9UL))
    {
        AS5600Fail(e);
        return;
    }

    conf = (((uint32_t)c[7] << 8) | c[8]) & 0x3FFFUL;

    p = PutStr(p, "# AS5600 ");        p = PutStr(p, e->name);
    p = PutStr(p, " conf=");           p = PutHex16(p, conf);
    p = PutStr(p, " OUTS=");           p = PutU32(p, (conf >> 4) & 3UL);
    p = PutStr(p, " PM=");             p = PutU32(p, conf & 3UL);
    p = PutStr(p, " zmco=");           p = PutU32(p, c[0] & 3U);
    p = PutStr(p, " zpos=");           p = PutU32(p, (((uint32_t)c[1] << 8) | c[2]) & 0x0FFFUL);
    p = PutStr(p, " mpos=");           p = PutU32(p, (((uint32_t)c[3] << 8) | c[4]) & 0x0FFFUL);
    p = PutStr(p, " mang=");           p = PutU32(p, (((uint32_t)c[5] << 8) | c[6]) & 0x0FFFUL);
    PutEnd(p);
    TxQueue(msg);
}

// =============================================
// ENCODER BOOKKEEPING
// =============================================

static void EncUpdate(Enc *e, uint32_t raw)
{
    int32_t step = (int32_t)raw - (int32_t)e->prev;

    e->raw = raw;

    if (step > HALF_REV)
    {
        step -= COUNTS_PER_REV;
    }
    else if (step < -HALF_REV)
    {
        step += COUNTS_PER_REV;
    }
    e->unwrapped += step;
    e->prev = raw;

    e->hist[e->histIdx & (HIST_LEN - 1UL)] = e->unwrapped;
    e->histIdx++;

    if (e->histIdx > VEL_WIN)
    {
        int32_t old = e->hist[(e->histIdx - 1UL - VEL_WIN) & (HIST_LEN - 1UL)];
        e->omega = (int32_t)(((int64_t)(e->unwrapped - old) * 6283185LL) /
                             ((int64_t)COUNTS_PER_REV * (int64_t)VEL_WIN));
    }
    else
    {
        e->omega = 0;
    }
}

// Called every tick after ReadAllAngles()
static void EncAfterRead(Enc *e)
{
    if (!e->present)
    {
        return;
    }

    if (e->ok)
    {
        if (e->failRun >= 2UL)
        {
            char *p = msg;
            p = PutStr(p, "# I2C BACK ");   p = PutStr(p, e->name);
            p = PutStr(p, " t=");           p = PutU32(p, sampleCount);
            p = PutStr(p, " missed_ms=");   p = PutU32(p, e->failRun);
            p = PutStr(p, " (counts re-synced, not continuous)");
            PutEnd(p);
            TxQueue(msg);
            e->prev = e->newRaw;
        }
        e->failRun = 0;
        EncUpdate(e, e->newRaw);
        return;
    }

    e->errors++;
    e->failRun++;
    if (e->failRun == 2UL)
    {
        e->dropouts++;
        TxEncEvent("# I2C LOST ", e);
    }
    if ((e->failRun % I2C_RECOVER_EVERY) == 0UL)
    {
        I2CBusRecover(e);
    }
    if (e->failRun >= I2C_GIVEUP)
    {
        e->present = false;
        TxEncEvent("# I2C GAVE UP (retry every 0.5 s) ", e);
    }
    EncUpdate(e, e->raw);           // hold the last angle this tick
}

// Absent sensor: one recovery + one read attempt
static void EncProbe(Enc *e)
{
    uint32_t r;

    I2CBusRecover(e);
    if (ReadAngleI2C(e, &r))
    {
        e->present = true;
        e->failRun = 0;
        e->prev = r;
        e->raw = r;
        TxEncEvent("# I2C FOUND (counts re-synced, not continuous) ", e);
    }
}

static void EncStartup(Enc *e)
{
    uint32_t tries;

    for (tries = 0; tries < 10UL; tries++)
    {
        if (ReadAngleI2C(e, &e->raw))
        {
            e->present = true;
            e->prev = e->raw;
            return;
        }
        I2CBusRecover(e);
    }
    e->present = false;
    e->raw = 0;
    e->prev = 0;
}

static void ZeroAll(void)
{
    uint32_t k;

    for (k = 0; k < NENC; k++)
    {
        Enc *e = encs[k];
        e->prev = e->raw;
        e->unwrapped = 0;
        e->histIdx = 0;
        e->omega = 0;
    }
    TxQueue("# ZERO (arm and pendulum)\r\n");
}

// =============================================
// MOTOR (BTS7960)
//   coast : EN low                  -> outputs off
//   run   : EN high, PWM on RPWM (fwd) or LPWM (rev)
//   brake : EN high, both inputs low -> both low sides on
// =============================================

static void MotorApply(void)
{
    int32_t pm = breakActive ? breakPm : dutyPm;
    uint32_t width;

    if (motorDir == 0)
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
        GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);
        return;
    }

    if (pm < 0)    pm = 0;
    if (pm > 1000) pm = 1000;

    width = (PWM_LOAD * (uint32_t)pm) / 1000UL;
    if (width >= PWM_LOAD)
    {
        width = PWM_LOAD - 1UL;
    }

    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);

    if (width == 0)
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
        return;
    }

    if (motorDir > 0)
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_1_BIT, false);
        PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, width);
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, true);
    }
    else
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT, false);
        PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, width);
        PWMOutputState(PWM0_BASE, PWM_OUT_1_BIT, true);
    }
}

static void MotorBrake(void)
{
    breakActive = false;
    motorDir = 0;
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
}

// Motor commands are refused if the limit is on but the arm angle is unknown
static bool MotorAllowed(void)
{
    if (limitOn && !arm.present)
    {
        TxQueue("# BLOCKED: arm encoder not answering, limit can't work (K = limit off)\r\n");
        return false;
    }
    return true;
}

static void CheckArmLimit(void)
{
    if (!limitOn || (motorDir == 0))
    {
        return;
    }
    // only stop motion that goes further out; driving back is allowed
    if (((arm.unwrapped >  ARM_LIMIT) && (motorDir > 0)) ||
        ((arm.unwrapped < -ARM_LIMIT) && (motorDir < 0)))
    {
        MotorBrake();
        TxLabelI32("# ARM LIMIT - braked at counts=", arm.unwrapped);
    }
}

// =============================================
// INIT
// =============================================

static void UART_Init(void)
{
    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);

    UARTConfigSetExpClk(UART0_BASE, SYS_CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 |
                        UART_CONFIG_STOP_ONE |
                        UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);
}

static void PWM_Init(void)
{
    SysCtlPWMClockSet(SYSCTL_PWMDIV_1);
    EnablePeriph(SYSCTL_PERIPH_PWM0);

    GPIOPinConfigure(GPIO_PB6_M0PWM0);
    GPIOPinConfigure(GPIO_PB7_M0PWM1);
    GPIOPinTypePWM(GPIO_PORTB_BASE, RPWM_PIN | LPWM_PIN);

    PWMGenConfigure(PWM0_BASE, PWM_GEN_0,
                    PWM_GEN_MODE_DOWN | PWM_GEN_MODE_NO_SYNC);
    PWMGenPeriodSet(PWM0_BASE, PWM_GEN_0, PWM_LOAD);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_0, 1);
    PWMPulseWidthSet(PWM0_BASE, PWM_OUT_1, 1);
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    PWMGenEnable(PWM0_BASE, PWM_GEN_0);

    GPIOPinTypeGPIOOutput(GPIO_PORTE_BASE, R_EN | L_EN);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);
}

static void Timer_Init(void)
{
    EnablePeriph(SYSCTL_PERIPH_TIMER0);
    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, (SYS_CLOCK_HZ / SAMPLE_HZ) - 1UL);
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER0_BASE, TIMER_A);
}

// =============================================
// BREAKAWAY TEST
// =============================================

static void StartBreakaway(int8_t dir)
{
    motorDir = dir;
    breakDir = dir;
    breakActive = true;
    breakPm = 0;
    breakTick = 0;
    breakStart = arm.unwrapped;

    MotorApply();
    TxLabelI32("# BREAKAWAY START dir=", (int32_t)dir);
}

static void UpdateBreakaway(void)
{
    if (ABS32(arm.unwrapped - breakStart) >= BREAK_MOVE)
    {
        char *p = msg;

        breakActive = false;
        motorDir = 0;
        MotorApply();

        p = PutStr(p, "# BREAKAWAY dir=");
        p = PutI32(p, (int32_t)breakDir);
        p = PutStr(p, " duty_permille=");
        p = PutI32(p, breakPm);
        PutEnd(p);
        TxQueue(msg);
        return;
    }

    breakTick++;
    if (breakTick >= BREAK_STEP_MS)
    {
        breakTick = 0;
        breakPm++;

        if (breakPm > BREAK_MAX_PM)
        {
            breakActive = false;
            motorDir = 0;
            MotorApply();
            TxQueue("# BREAKAWAY ABORTED: no motion below 60 % duty\r\n");
        }
        else
        {
            MotorApply();
        }
    }
}

// =============================================
// COMMANDS
// =============================================

static void PrintDuty(void)
{
    TxLabelI32("# DUTY_PERMILLE ", dutyPm);
}

static void HandleCommand(char c)
{
    if ((c >= '0') && (c <= '9'))
    {
        dutyPm = (int32_t)(c - '0') * 100L;
        MotorApply();
        PrintDuty();
        return;
    }

    switch (c)
    {
    case 'F': case 'f':
        if (!MotorAllowed()) break;
        breakActive = false; motorDir = 1;  MotorApply();
        TxQueue("# FORWARD\r\n");
        break;

    case 'R': case 'r':
        if (!MotorAllowed()) break;
        breakActive = false; motorDir = -1; MotorApply();
        TxQueue("# REVERSE\r\n");
        break;

    case 'S': case 's':
        breakActive = false; motorDir = 0;  MotorApply();
        TxQueue("# STOPPED (coast)\r\n");
        break;

    case 'B': case 'b':
        MotorBrake();
        TxQueue("# BRAKE\r\n");
        break;

    case 'M': case 'm':
        dutyPm = 1000; MotorApply(); PrintDuty();
        break;

    case '+': case '=':
        dutyPm += 10; if (dutyPm > 1000) dutyPm = 1000;
        MotorApply(); PrintDuty();
        break;

    case '-': case '_':
        dutyPm -= 10; if (dutyPm < 0) dutyPm = 0;
        MotorApply(); PrintDuty();
        break;

    case '>':
        if (MotorAllowed()) StartBreakaway(1);
        break;

    case '<':
        if (MotorAllowed()) StartBreakaway(-1);
        break;

    case 'K': case 'k':
        limitOn = !limitOn;
        TxQueue(limitOn ? "# ARM LIMIT ON (+-180 deg from Z)\r\n"
                        : "# ARM LIMIT OFF - watch the pendulum wires!\r\n");
        break;

    case 'T': case 't':
        trial++;
        TxLabelI32("# TRIAL ", (int32_t)trial);
        break;

    case 'Z': case 'z':
        ZeroAll();
        break;

    case 'L': case 'l':
        logMode = (logMode + 1UL) % 3UL;
        if (logMode == 0UL)      TxQueue("# LOG OFF\r\n");
        else if (logMode == 1UL) TxQueue("# LOG AUTO (only while running)\r\n");
        else                     TxQueue("# LOG ALWAYS\r\n");
        break;

    case 'I': case 'i':
        AS5600Dump(&arm);
        AS5600Dump(&pend);
        break;

    case 'W': case 'w':
        watchI2C = !watchI2C;
        TxQueue(watchI2C ? "# AS5600 WATCH ON (5/s) - turn the shafts\r\n"
                         : "# AS5600 WATCH OFF\r\n");
        break;

    case 'P': case 'p':
        {
            char *p = msg;
            p = PutStr(p, "# STATUS trial=");  p = PutU32(p, trial);
            p = PutStr(p, " arm=");            p = PutI32(p, arm.unwrapped);
            p = PutStr(p, arm.present ? "" : "(absent)");
            p = PutStr(p, " pend=");           p = PutI32(p, pend.unwrapped);
            p = PutStr(p, pend.present ? "" : "(absent)");
            p = PutStr(p, " err a/p=");        p = PutU32(p, arm.errors);
            *p++ = '/';                        p = PutU32(p, pend.errors);
            p = PutStr(p, " drops a/p=");      p = PutU32(p, arm.dropouts);
            *p++ = '/';                        p = PutU32(p, pend.dropouts);
            p = PutStr(p, " duty_pm=");        p = PutI32(p, dutyPm);
            p = PutStr(p, " dir=");            p = PutI32(p, (int32_t)motorDir);
            p = PutStr(p, " limit=");          p = PutU32(p, limitOn ? 1UL : 0UL);
            p = PutStr(p, " overruns=");       p = PutU32(p, overruns);
            p = PutStr(p, " dropped=");        p = PutU32(p, txDropped);
            PutEnd(p);
            TxQueue(msg);
        }
        break;

    default:
        break;
    }
}

// =============================================
// LOGGING
// =============================================

static void LogRow(void)
{
    int32_t pm = 0;
    char *p = msg;

    if (motorDir != 0)
    {
        pm = (breakActive ? breakPm : dutyPm) * (int32_t)motorDir;
    }

    p = PutU32(p, trial);          *p++ = ',';
    p = PutU32(p, sampleCount);    *p++ = ',';
    p = PutU32(p, arm.raw);        *p++ = ',';
    p = PutI32(p, arm.unwrapped);  *p++ = ',';
    p = PutI32(p, arm.omega);      *p++ = ',';
    p = PutI32(p, pm);             *p++ = ',';
    p = PutU32(p, pend.raw);       *p++ = ',';
    p = PutI32(p, pend.unwrapped); *p++ = ',';
    p = PutI32(p, pend.omega);
    PutEnd(p);
    TxQueue(msg);
}

// =============================================
// MAIN
// =============================================

int main(void)
{
    uint32_t k;

    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);     // 80 MHz

    EnablePeriph(SYSCTL_PERIPH_GPIOA);
    EnablePeriph(SYSCTL_PERIPH_GPIOB);
    EnablePeriph(SYSCTL_PERIPH_GPIOE);
    EnablePeriph(SYSCTL_PERIPH_UART0);

    UART_Init();
    PWM_Init();
    I2C_Init(&arm);
    I2C_Init(&pend);

    motorDir = 0;
    MotorApply();

    EncStartup(&arm);
    EncStartup(&pend);

    UARTSendBlocking("\r\n# FURUTA DAQ v2.5 | arm AS5600 on I2C0 (PB2/PB3) + pendulum AS5600 on I2C1 (PA6/PA7) | 1 kHz sample, 100 Hz log\r\n");
    UARTSendBlocking(arm.present  ? "# arm encoder OK\r\n"
                                  : "# WARNING: arm encoder not answering - check SCL->PB2, SDA->PB3\r\n");
    UARTSendBlocking(pend.present ? "# pendulum encoder OK\r\n"
                                  : "# WARNING: pendulum encoder not answering - check SCL->PA6, SDA->PA7\r\n");
    UARTSendBlocking("# ARM LIMIT ON: +-180 deg from power-up/Z position (K toggles). Press Z with arm centred, pendulum hanging still\r\n");
    UARTSendBlocking("# F/R run | S stop (coast) | B brake | 0-9 duty 0-90% | M 100% | +/- 1% | > / < breakaway\r\n");
    UARTSendBlocking("# T next trial | Z zero both | L log AUTO/ALWAYS/OFF | P status | I dump | W watch\r\n");
    UARTSendBlocking("trial,t_ms,raw,counts,omega_mrad_s,duty_pm,p_raw,p_counts,p_omega_mrad_s\r\n");

    Timer_Init();

    while (1)
    {
        while (!(TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT))
        {
            TxPump();
        }
        TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
        sampleCount++;

        ReadAllAngles();
        for (k = 0; k < NENC; k++)
        {
            EncAfterRead(encs[k]);
        }

        // absent sensors: one retry every 0.5 s, staggered
        if (!arm.present && ((sampleCount % I2C_PROBE_MS) == 0UL))
        {
            EncProbe(&arm);
        }
        if (!pend.present && ((sampleCount % I2C_PROBE_MS) == (I2C_PROBE_MS / 2UL)))
        {
            EncProbe(&pend);
        }

        CheckArmLimit();

        while (UARTCharsAvail(UART0_BASE))
        {
            HandleCommand((char)UARTCharGetNonBlocking(UART0_BASE));
        }

        if (breakActive)
        {
            UpdateBreakaway();
        }

        if (motorDir != 0)
        {
            tailTicks = 500UL;
        }
        else if (tailTicks > 0UL)
        {
            tailTicks--;
        }

        if (((logMode == 2UL) ||
             ((logMode == 1UL) && ((motorDir != 0) || (tailTicks > 0UL)))) &&
            ((sampleCount % LOG_DIV) == 0UL))
        {
            LogRow();
        }

        if (watchI2C)
        {
            if ((sampleCount % 200UL) == 0UL)
            {
                AS5600StatusLine(&arm, "# W ");
            }
            else if ((sampleCount % 200UL) == 100UL)
            {
                AS5600StatusLine(&pend, "# W ");
            }
        }

        TxPump();

        if (TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT)
        {
            overruns++;
        }
    }
}
