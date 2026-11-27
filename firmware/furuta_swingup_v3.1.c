//*****************************************************************************
// Furuta pendulum - SWING-UP + BALANCE CONTROLLER (v3.1)
//
// Balance: discrete LQR from matlab\design_lqr.m (Ts = 1 ms, sim_balance.m)
//          V = -(K_TH*(th-th_ref) + K_AL*al + K_THD*thd + K_ALD*ald)
// Swing-up: adaptive energy pumping (matlab\sim_swing_adapt.m): the arm is
//          driven to +-A in step with the pendulum; A grows until the
//          pendulum gets higher, energy regulation stops it going over.
//
// USE:  arm centred, pendulum hanging still ->  E = start,  L = log,  S = stop
//
// USER CONSTRAINTS
//   * Arm limited to -135 .. +135 deg from the start (centre) position.
//     Past the limit the motor is BRAKED and everything stops.
//     (swing-up keeps the arm within +-100 deg target, sim max 117 deg)
//   * LQR only takes over when the pendulum is >= ENGAGE_FROM_DOWN_DEG (165)
//     from hanging; it lets go below RELEASE_FROM_DOWN_DEG (150) and the
//     swing-up starts again.
//
// PINS (same as rig test / v2.5)
//   PB6 = RPWM (M0PWM0, 20 kHz)   PB7 = LPWM (M0PWM1)
//   PE3 = R_EN                    PE4 = L_EN
//   PB2/PB3 = I2C0 SCL/SDA  -> ARM AS5600
//   PA6/PA7 = I2C1 SCL/SDA  -> PENDULUM AS5600
//   PA0/PA1 = UART0 115200 (COM port)
//
// ANGLES (match matlab\furuta_params.m)
//   th  : arm angle, 0 at Z, positive = the way the motor turns for +V
//   al  : pendulum angle, 0 = UPRIGHT, positive = tipped towards +th
//   Z must be pressed with the arm centred and the pendulum HANGING STILL.
//
// SIGN CHECK (done 2026-11-26: arm +1, pendulum -1; redo if wiring changes):
//   1. Z, then J (jog): arm turns ~15 deg each way. Firmware fixes the arm
//      sign itself and tells you the value for ARM_SIGN_DEFAULT.
//   2. W (watch), lift the pendulum to upright, tip it towards the side the
//      arm went FIRST in the jog: "al" must go POSITIVE. If not press 2
//      (flips the pendulum sign) and put that into PEND_SIGN_DEFAULT.
//
// KEYS
//   E START (zero here, swing up, LQR catch)   L log on/off   S / space STOP
//   B hand-catch only (you lift it) | F friction compensation on/off
//   W watch angles | J jog/sign test | Z zero | I sensors | P status
//   1 flip arm sign | 2 flip pendulum sign
//
// CSV (100 Hz while L is on):
//   t_ms,mode,th_mrad,al_mrad,thd_mrad_s,ald_mrad_s,u_mV,duty_pm
//   mode: 0 idle, 1 hand-catch waiting, 2 balancing (LQR), 3 swinging up
//*****************************************************************************

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "inc/hw_memmap.h"
#include "driverlib/sysctl.h"
#include "driverlib/gpio.h"
#include "driverlib/uart.h"
#include "driverlib/pin_map.h"
#include "driverlib/timer.h"
#include "driverlib/pwm.h"
#include "driverlib/i2c.h"
#include "driverlib/fpu.h"

// ---------------- LQR gains (matlab\lqr_gains.h, 2026-11-26 18:16) ----------
// Q = diag([4 400 0.01 0.04]), R = 1/64, Ts = 1 ms
// Kt = 0.127 (torque test, all 19 points to 1117 g), Jm = 0.81e-4
#define K_TH            (-15.050609f)   // V per rad
#define K_AL            (-193.563176f)  // V per rad
#define K_THD           (-7.067038f)    // V per rad/s
#define K_ALD           (-11.362987f)   // V per rad/s

#define V_SUPPLY        (12.0f)
#define V_LIMIT         (12.0f)         // clamp on the controller output
// Friction compensation (key F toggles, starts OFF). The assembled arm needs
// ~4.6-5.8 V to start moving with +V and ~3.5 V with -V (J test), much more
// than the bare motor. FF adds about 60 % of that in the direction of the
// command, blended in linearly over +-FF_BAND so it can't chatter at u = 0.
#define FF_DEFAULT_ON   0
#define V_FF_POS        (3.0f)          // added when u > 0
#define V_FF_NEG        (2.1f)          // subtracted when u < 0
#define FF_BAND         (1.0f)          // V

// ---------------- Signs (set after the J / W check) --------------------------
#define ARM_SIGN_DEFAULT   (1)          // +1 or -1   (J test 2026-11-26: +1)
#define PEND_SIGN_DEFAULT  (-1)         // +1 or -1   (W test 2026-11-26: -1)
#define MOTOR_SIGN         (1)          // leave at +1 (th sign is fixed via ARM_SIGN)

// ---------------- Constraints ------------------------------------------------
#define ARM_LIMIT_DEG          (135.0f)
#define ENGAGE_FROM_DOWN_DEG   (165.0f)  // start balancing (|al| <= 15 deg)
#define RELEASE_FROM_DOWN_DEG  (150.0f)  // give up       (|al| >  30 deg)
#define ENGAGE_MAX_ALD         (6.0f)    // rad/s, don't engage on a fast pass
#define ENGAGE_ARM_MARGIN_DEG  (15.0f)   // only engage if |th| < limit - margin
#define REF_RAMP_RAD_S         (0.3f)    // th_ref slides back to 0 after engage

// ---------------- Swing-up (matlab\sim_swing_adapt.m, Kt 0.127 / Jm 0.81e-4:
// 17/18 friction+inertia cases swing up and catch, arm max 117 deg) ----------
// theta_ref = -s*A,  s = sign(ald*cos(al));  V = SW_KP*(theta_ref - th) - SW_KD*thd
// A grows by SW_A_STEP every half swing that doesn't get higher (cap SW_A_CAP);
// energy regulation scales A towards 0 (and negative) near the upright energy.
#define SW_A0           (40.0f * 0.0174533f)
#define SW_A_STEP       (8.0f  * 0.0174533f)
#define SW_A_CAP        (100.0f * 0.0174533f)
#define SW_KP           (40.0f)          // V per rad
#define SW_KD           (0.4f)           // V per rad/s
#define SW_FE           (0.08f)          // taper band, fraction of 2mgl
#define SW_EOFF         (0.03f)          // aim slightly above upright energy
#define SW_TIMEOUT_MS   30000UL
#define P_JP            (1.641e-4f)      // pendulum inertia about pivot
#define P_MGL           (0.017878f)      // mp*g*lp
#define P_MGL2          (2.0f * P_MGL)

#define COUNTS_PER_REV  4096L
#define HALF_REV        2048L
#define RAD_PER_COUNT   (0.001533981f)   // 2*pi/4096
#define DEG_TO_COUNTS(d) ((int32_t)((d) * 4096.0f / 360.0f))
#define ARM_LIMIT_COUNTS DEG_TO_COUNTS(ARM_LIMIT_DEG)                    // 1536
#define ENGAGE_AL_COUNTS DEG_TO_COUNTS(180.0f - ENGAGE_FROM_DOWN_DEG)    // 170
#define RELEASE_AL_COUNTS DEG_TO_COUNTS(180.0f - RELEASE_FROM_DOWN_DEG)  // 341
#define ENGAGE_TH_COUNTS DEG_TO_COUNTS(ARM_LIMIT_DEG - ENGAGE_ARM_MARGIN_DEG)

// ---------------- Timing -----------------------------------------------------
#define SYS_CLOCK_HZ    80000000UL
#define SAMPLE_HZ       1000UL
#define TS              (0.001f)
#define LOG_DIV         10UL
#define PWM_HZ          20000UL
#define PWM_LOAD        (SYS_CLOCK_HZ / PWM_HZ)
#define VEL_WIN         20UL            // velocity window, same as the sim (W = 20)
#define HIST_LEN        32UL

// ---------------- Pins -------------------------------------------------------
#define R_EN            GPIO_PIN_3      // PE3
#define L_EN            GPIO_PIN_4      // PE4

// ---------------- AS5600 -----------------------------------------------------
#define AS5600_ADDR       0x36
#define I2C_TIMEOUT       5000UL
#define I2C_RECOVER_EVERY 5UL
#define I2C_GIVEUP        200UL
#define I2C_PROBE_MS      500UL
#define I2C_HALF_US       133UL

#define TX_BUF_SIZE     4096UL
#define ABS32(x)        (((x) < 0) ? -(x) : (x))

typedef struct
{
    const char *name;
    uint32_t i2c, periph, port, sclPin, sdaPin, sclCfg, sdaCfg;
    bool     present;
    bool     ok;
    uint32_t newRaw, raw, prev;
    uint32_t errors, failRun, dropouts;
    int32_t  unwrapped;
    int32_t  hist[HIST_LEN];
    uint32_t histIdx;
} Enc;

static Enc arm  = { "arm",  I2C0_BASE, SYSCTL_PERIPH_I2C0, GPIO_PORTB_BASE,
                    GPIO_PIN_2, GPIO_PIN_3, GPIO_PB2_I2C0SCL, GPIO_PB3_I2C0SDA };
static Enc pend = { "pend", I2C1_BASE, SYSCTL_PERIPH_I2C1, GPIO_PORTA_BASE,
                    GPIO_PIN_6, GPIO_PIN_7, GPIO_PA6_I2C1SCL, GPIO_PA7_I2C1SDA };
#define NENC 2
static Enc *const encs[NENC] = { &arm, &pend };

// ---------------- State ------------------------------------------------------
enum { MODE_IDLE = 0, MODE_ARMED = 1, MODE_BALANCE = 2, MODE_SWING = 3 };
static uint32_t mode = MODE_IDLE;
static bool     autoSwing = false;       // started with E: re-swing after a fall
static float    swA = 0.0f, swPeak = 0.0f, swLastPeak = 0.0f;
static int32_t  swDir = 1;
static uint32_t swStart = 0;
static bool     zeroed = false;
static int32_t  armSign  = ARM_SIGN_DEFAULT;
static int32_t  pendSign = PEND_SIGN_DEFAULT;

static uint32_t sampleCount = 0;
static int32_t  thC = 0, alC = 0;        // counts: arm from Z, pendulum from upright
static float    th = 0, al = 0, thd = 0, ald = 0, thRef = 0, uV = 0;
static int32_t  dutyOut = 0;

static bool     ffOn = (FF_DEFAULT_ON != 0);
static bool     logAlways = false;
static bool     watch = false;
static uint32_t overruns = 0, txDropped = 0;

static char     txBuf[TX_BUF_SIZE];
static uint32_t txHead = 0, txTail = 0;
static char     msg[200];

// =============================================================================
// UART
// =============================================================================
static void UARTSendBlocking(const char *s)
{
    while (*s) { UARTCharPut(UART0_BASE, *s++); }
}

static void TxQueue(const char *s)
{
    uint32_t len = (uint32_t)strlen(s);
    uint32_t used = (txHead - txTail) & (TX_BUF_SIZE - 1UL);
    uint32_t i;
    if (len > (TX_BUF_SIZE - 1UL - used)) { txDropped++; return; }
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

// =============================================================================
// TEXT
// =============================================================================
static char *PutStr(char *p, const char *s) { while (*s) { *p++ = *s++; } return p; }

static char *PutU32(char *p, uint32_t v)
{
    char t[10]; int n = 0;
    do { t[n++] = (char)('0' + (v % 10UL)); v /= 10UL; } while (v);
    while (n) { *p++ = t[--n]; }
    return p;
}

static char *PutI32(char *p, int32_t v)
{
    if (v < 0) { *p++ = '-'; return PutU32(p, (uint32_t)(-(int64_t)v)); }
    return PutU32(p, (uint32_t)v);
}

// float -> "+12.3"
static char *PutF1(char *p, float x)
{
    int32_t v = (int32_t)((x >= 0.0f) ? (x * 10.0f + 0.5f) : (x * 10.0f - 0.5f));
    uint32_t a = (uint32_t)((v < 0) ? -v : v);
    *p++ = (v < 0) ? '-' : '+';
    p = PutU32(p, a / 10UL);
    *p++ = '.';
    *p++ = (char)('0' + (a % 10UL));
    return p;
}

static char *PutEnd(char *p) { *p++ = '\r'; *p++ = '\n'; *p = '\0'; return p; }

static void TxLine(const char *a, int32_t v)
{
    char *p = msg;
    p = PutStr(p, a); p = PutI32(p, v); PutEnd(p); TxQueue(msg);
}

static int32_t ToMilli(float x)
{
    return (int32_t)((x >= 0.0f) ? (x * 1000.0f + 0.5f) : (x * 1000.0f - 0.5f));
}

#define RAD2DEG(x) ((x) * 57.29578f)

static void EnablePeriph(uint32_t p)
{
    SysCtlPeripheralEnable(p);
    while (!SysCtlPeripheralReady(p)) { }
}

// =============================================================================
// AS5600 over I2C (one bus per sensor, both read in parallel every 1 ms)
// =============================================================================
static void I2CPinsToI2C(Enc *e)
{
    GPIOPinConfigure(e->sclCfg);
    GPIOPinConfigure(e->sdaCfg);
    GPIOPinTypeI2CSCL(e->port, e->sclPin);
    GPIOPinTypeI2C(e->port, e->sdaPin);
    I2CMasterInitExpClk(e->i2c, SYS_CLOCK_HZ, false);      // 100 kHz
}

static void I2CBusRecover(Enc *e)
{
    uint32_t k;
    GPIOPinTypeGPIOInput(e->port, e->sdaPin);
    GPIOPinTypeGPIOOutputOD(e->port, e->sclPin);
    GPIOPinWrite(e->port, e->sclPin, e->sclPin);
    SysCtlDelay(I2C_HALF_US);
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
    I2CPinsToI2C(e);
}

static bool I2CWaitDone(uint32_t b)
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
        if (!I2CWaitDone(b)) return false;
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
        if ((i + 2UL) < n)       I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_CONT);
        else if ((i + 2UL) == n) I2CMasterControl(b, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
    }
    return true;
}

static bool ReadAngleI2C(Enc *e, uint32_t *raw)
{
    uint8_t b[2];
    if (!AS5600Read(e, 0x0C, b, 2UL)) return false;
    *raw = (((uint32_t)b[0] << 8) | b[1]) & 0x0FFFUL;
    return true;
}

static void WaitAll(uint32_t errStopCmd)
{
    uint32_t t = 0, k;
    bool busy;
    SysCtlDelay(20);
    do
    {
        busy = false;
        for (k = 0; k < NENC; k++)
            if (encs[k]->ok && I2CMasterBusy(encs[k]->i2c)) busy = true;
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

static void EncUpdate(Enc *e, uint32_t raw)
{
    int32_t step = (int32_t)raw - (int32_t)e->prev;
    e->raw = raw;
    if (step > HALF_REV)       step -= COUNTS_PER_REV;
    else if (step < -HALF_REV) step += COUNTS_PER_REV;
    e->unwrapped += step;
    e->prev = raw;
    e->hist[e->histIdx & (HIST_LEN - 1UL)] = e->unwrapped;
    e->histIdx++;
}

// counts moved over the last VEL_WIN samples (0 until the window is full)
static int32_t EncWindow(const Enc *e)
{
    if (e->histIdx <= VEL_WIN) return 0;
    return e->unwrapped - e->hist[(e->histIdx - 1UL - VEL_WIN) & (HIST_LEN - 1UL)];
}

static void TxEnc(const char *what, const Enc *e)
{
    char *p = msg;
    p = PutStr(p, what); p = PutStr(p, e->name);
    p = PutStr(p, " t="); p = PutU32(p, sampleCount);
    PutEnd(p); TxQueue(msg);
}

static void EncAfterRead(Enc *e)
{
    if (!e->present) return;
    if (e->ok)
    {
        if (e->failRun >= 2UL)
        {
            TxEnc("# I2C BACK (re-synced) ", e);
            e->prev = e->newRaw;
        }
        e->failRun = 0;
        EncUpdate(e, e->newRaw);
        return;
    }
    e->errors++;
    e->failRun++;
    if (e->failRun == 2UL)                    { e->dropouts++; TxEnc("# I2C LOST ", e); }
    if ((e->failRun % I2C_RECOVER_EVERY) == 0UL) I2CBusRecover(e);
    if (e->failRun >= I2C_GIVEUP)             { e->present = false; TxEnc("# I2C GAVE UP ", e); }
    EncUpdate(e, e->raw);
}

static void EncProbe(Enc *e)
{
    uint32_t r;
    I2CBusRecover(e);
    if (ReadAngleI2C(e, &r))
    {
        e->present = true; e->failRun = 0; e->prev = r; e->raw = r;
        TxEnc("# I2C FOUND ", e);
    }
}

static void EncStartup(Enc *e)
{
    uint32_t k;
    for (k = 0; k < 10UL; k++)
    {
        if (ReadAngleI2C(e, &e->raw)) { e->present = true; e->prev = e->raw; return; }
        I2CBusRecover(e);
    }
    e->present = false;
}

static bool EncHealthy(const Enc *e) { return e->present && (e->failRun < 2UL); }

static void SensorCheck(Enc *e)
{
    uint8_t st, agc;
    char *p = msg;
    p = PutStr(p, "# "); p = PutStr(p, e->name); p = PutStr(p, ": ");
    if (!AS5600Read(e, 0x0B, &st, 1UL) || !AS5600Read(e, 0x1A, &agc, 1UL))
    {
        p = PutStr(p, "NO REPLY");
    }
    else
    {
        p = PutStr(p, "I2C OK MD=");  p = PutU32(p, (st >> 5) & 1U);
        p = PutStr(p, " ML=");        p = PutU32(p, (st >> 4) & 1U);
        p = PutStr(p, " MH=");        p = PutU32(p, (st >> 3) & 1U);
        p = PutStr(p, " agc=");       p = PutU32(p, agc);
    }
    PutEnd(p); TxQueue(msg);
}

// =============================================================================
// MOTOR (BTS7960, sign-magnitude, other side low = 0 V across the motor)
// =============================================================================
static void MotorOff(void)              // coast
{
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, 0);
    uV = 0.0f; dutyOut = 0;
}

static void MotorBrake(void)            // both low sides on
{
    PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
    uV = 0.0f; dutyOut = 0;
}

static void MotorVolts(float v)
{
    int32_t pm;
    uint32_t w;

    if (v >  V_LIMIT) v =  V_LIMIT;
    if (v < -V_LIMIT) v = -V_LIMIT;
    uV = v;

    pm = (int32_t)(v * (1000.0f / V_SUPPLY)) * MOTOR_SIGN;
    if (pm >  1000) pm =  1000;
    if (pm < -1000) pm = -1000;
    dutyOut = pm;

    w = (PWM_LOAD * (uint32_t)ABS32(pm)) / 1000UL;
    if (w >= PWM_LOAD) w = PWM_LOAD - 1UL;

    GPIOPinWrite(GPIO_PORTE_BASE, R_EN | L_EN, R_EN | L_EN);
    if (w == 0UL)
    {
        PWMOutputState(PWM0_BASE, PWM_OUT_0_BIT | PWM_OUT_1_BIT, false);
    }
    else if (pm > 0)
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

// =============================================================================
// INIT
// =============================================================================
static void HW_Init(void)
{
    SysCtlClockSet(SYSCTL_SYSDIV_2_5 | SYSCTL_USE_PLL |
                   SYSCTL_OSC_MAIN | SYSCTL_XTAL_16MHZ);       // 80 MHz
    FPUEnable();
    FPULazyStackingEnable();

    EnablePeriph(SYSCTL_PERIPH_GPIOA);
    EnablePeriph(SYSCTL_PERIPH_GPIOB);
    EnablePeriph(SYSCTL_PERIPH_GPIOE);
    EnablePeriph(SYSCTL_PERIPH_GPIOF);
    EnablePeriph(SYSCTL_PERIPH_UART0);
    EnablePeriph(SYSCTL_PERIPH_PWM0);
    EnablePeriph(SYSCTL_PERIPH_TIMER0);
    EnablePeriph(arm.periph);
    EnablePeriph(pend.periph);

    // LED: blue = idle, green = armed, red = balancing
    GPIOPinTypeGPIOOutput(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);

    GPIOPinConfigure(GPIO_PA0_U0RX);
    GPIOPinConfigure(GPIO_PA1_U0TX);
    GPIOPinTypeUART(GPIO_PORTA_BASE, GPIO_PIN_0 | GPIO_PIN_1);
    UARTConfigSetExpClk(UART0_BASE, SYS_CLOCK_HZ, 115200,
                        UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
    UARTEnable(UART0_BASE);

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

    I2CPinsToI2C(&arm);  I2CBusRecover(&arm);
    I2CPinsToI2C(&pend); I2CBusRecover(&pend);

    TimerConfigure(TIMER0_BASE, TIMER_CFG_PERIODIC);
    TimerLoadSet(TIMER0_BASE, TIMER_A, (SYS_CLOCK_HZ / SAMPLE_HZ) - 1UL);
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
    TimerEnable(TIMER0_BASE, TIMER_A);
}

// =============================================================================
// 1 ms SERVICE: wait for the tick, read both sensors, build the state
// =============================================================================
static void ServiceTick(void)
{
    uint32_t k;
    int32_t pd;

    while (!(TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT)) { TxPump(); }
    TimerIntClear(TIMER0_BASE, TIMER_TIMA_TIMEOUT);
    sampleCount++;

    ReadAllAngles();
    for (k = 0; k < NENC; k++) EncAfterRead(encs[k]);
    if (!arm.present  && ((sampleCount % I2C_PROBE_MS) == 0UL))                  EncProbe(&arm);
    if (!pend.present && ((sampleCount % I2C_PROBE_MS) == (I2C_PROBE_MS / 2UL))) EncProbe(&pend);

    // arm: counts from Z;  pendulum: counts from UPRIGHT, wrapped to -2048..2047
    thC = armSign * arm.unwrapped;
    pd  = pendSign * pend.unwrapped - HALF_REV;
    pd %= COUNTS_PER_REV;
    if (pd >= HALF_REV)  pd -= COUNTS_PER_REV;
    if (pd < -HALF_REV)  pd += COUNTS_PER_REV;
    alC = pd;

    th  = (float)thC * RAD_PER_COUNT;
    al  = (float)alC * RAD_PER_COUNT;
    thd = (float)(armSign  * EncWindow(&arm))  * (RAD_PER_COUNT / ((float)VEL_WIN * TS));
    ald = (float)(pendSign * EncWindow(&pend)) * (RAD_PER_COUNT / ((float)VEL_WIN * TS));
}

static void SetLed(void)
{
    uint8_t c = (mode == MODE_BALANCE) ? GPIO_PIN_1 :
                (mode == MODE_SWING)   ? (GPIO_PIN_1 | GPIO_PIN_2) :
                (mode == MODE_ARMED)   ? GPIO_PIN_3 : GPIO_PIN_2;
    GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, c);
}

static void GoIdle(const char *why, bool brake)
{
    if (brake) MotorBrake(); else MotorOff();
    mode = MODE_IDLE;
    autoSwing = false;
    TxQueue(why);
    SetLed();
}

// =============================================================================
// SWING-UP (energy pumping, adaptive stroke), called every 1 ms in MODE_SWING
// =============================================================================
static void SwingStart(void)
{
    swA = SW_A0; swPeak = 0.0f; swLastPeak = 0.0f; swDir = 1;
    swStart = sampleCount;
    mode = MODE_SWING;
    SetLed();
    TxLine("# SWING-UP start t=", (int32_t)sampleCount);
}

static void SwingUp(void)
{
    float E, s, f, u, height;
    int32_t d;

    if ((sampleCount - swStart) > SW_TIMEOUT_MS)
    {
        GoIdle("# SWING-UP gave up after 30 s - motor off (try F, then E)\r\n", false);
        return;
    }

    // pendulum energy, 0 = upright at rest, -2mgl = hanging at rest
    E = 0.5f * P_JP * ald * ald + P_MGL * (cosf(al) - 1.0f);

    // half-swing bookkeeping at the turning points (ald changes sign)
    height = 3.14159265f - ((al < 0.0f) ? -al : al);     // angle from hanging
    if (height > swPeak) swPeak = height;
    d = (ald > 0.0f) ? 1 : ((ald < 0.0f) ? -1 : swDir);
    if (d != swDir)
    {
        if ((swPeak < (170.0f * 0.0174533f)) && (swPeak < swLastPeak + (2.0f * 0.0174533f)))
        {
            swA += SW_A_STEP;
            if (swA > SW_A_CAP) swA = SW_A_CAP;
        }
        swLastPeak = swPeak;
        swPeak = 0.0f;
        swDir = d;
    }

    s = ((ald * cosf(al)) >= 0.0f) ? 1.0f : -1.0f;
    f = (SW_EOFF * P_MGL2 - E) / (SW_FE * P_MGL2);
    if (f >  1.0f) f =  1.0f;
    if (f < -1.0f) f = -1.0f;

    u = SW_KP * (-s * swA * f - th) - SW_KD * thd;
    MotorVolts(u);                               // clamps to +-V_LIMIT
}

// =============================================================================
// CONTROLLER (called every 1 ms)
// =============================================================================
static void Control(void)
{
    float u;

    if (mode == MODE_IDLE) return;

    if (!EncHealthy(&arm) || !EncHealthy(&pend))
    {
        GoIdle("# STOP: encoder lost - motor off\r\n", false);
        return;
    }

    if (ABS32(thC) > ARM_LIMIT_COUNTS)
    {
        if ((mode == MODE_BALANCE) || (mode == MODE_SWING))
        {
            TxLine("# ARM LIMIT +-135 deg - braked, th_counts=", thC);
            GoIdle("# stopped - centre the arm, let the pendulum hang, press E\r\n", true);
        }
        return;                                  // armed: just don't engage
    }

    // catch: from hand-lift (ARMED) or from swing-up (SWING)
    if ((mode == MODE_ARMED) || (mode == MODE_SWING))
    {
        if ((ABS32(alC) <= ENGAGE_AL_COUNTS) &&
            (ald < ENGAGE_MAX_ALD) && (ald > -ENGAGE_MAX_ALD) &&
            (ABS32(thC) < ENGAGE_TH_COUNTS))
        {
            thRef = th;                          // bumpless start
            mode  = MODE_BALANCE;
            SetLed();
            TxLine("# CATCH -> LQR at t=", (int32_t)sampleCount);
        }
        else if (mode == MODE_SWING)
        {
            SwingUp();
            return;
        }
        else
        {
            return;
        }
    }

    // ----- MODE_BALANCE -----
    if (ABS32(alC) > RELEASE_AL_COUNTS)
    {
        TxLine("# FELL (past 30 deg) at t=", (int32_t)sampleCount);
        if (autoSwing)
        {
            SwingStart();                        // swing it back up
        }
        else
        {
            MotorOff();
            mode = MODE_ARMED;                   // re-engages if lifted again
            SetLed();
        }
        return;
    }

    // slide the arm set-point back to the centre
    if (thRef > 0.0f) { thRef -= REF_RAMP_RAD_S * TS; if (thRef < 0.0f) thRef = 0.0f; }
    else if (thRef < 0.0f) { thRef += REF_RAMP_RAD_S * TS; if (thRef > 0.0f) thRef = 0.0f; }

    u = -(K_TH * (th - thRef) + K_AL * al + K_THD * thd + K_ALD * ald);
    if (ffOn)
    {
        float s = u / FF_BAND;
        if (s >  1.0f) s =  1.0f;
        if (s < -1.0f) s = -1.0f;
        u += (s > 0.0f) ? (s * V_FF_POS) : (s * V_FF_NEG);
    }
    MotorVolts(u);
}

// =============================================================================
// JOG / SIGN TEST: ~15 deg forward (+V), brake, back again
// =============================================================================
// Ramp the voltage up from JOG_V_START (+10 V/s) until the arm starts to
// move, keep that voltage until it has turned stopCounts, then brake.
// *vBreak = voltage at which it started moving (0 if it never moved).
#define JOG_V_START   (1.0f)
#define JOG_V_MAX     (8.0f)            // ~67 % duty
#define JOG_V_RATE    (10.0f)           // V per second while ramping
#define JOG_MOVED     (8L)              // counts (~0.7 deg) = "it moved"

static int32_t JogOneWay(float dir, int32_t stopCounts, float *vBreak)
{
    int32_t start = arm.unwrapped;               // raw (unsigned by armSign)
    float v = JOG_V_START;
    bool moving = false;
    uint32_t t;

    *vBreak = 0.0f;
    for (t = 0; t < 2000UL; t++)
    {
        MotorVolts(dir * v);
        ServiceTick();
        if (!EncHealthy(&arm) || (ABS32(thC) > ARM_LIMIT_COUNTS)) break;
        if (!moving)
        {
            if (ABS32(arm.unwrapped - start) >= JOG_MOVED)
            {
                moving = true;
                *vBreak = v;
            }
            else if (v < JOG_V_MAX)
            {
                v += JOG_V_RATE * TS;
            }
            else if (t > 1500UL)
            {
                break;                           // never moved
            }
        }
        if (ABS32(arm.unwrapped - start) >= stopCounts) break;
    }
    MotorBrake();
    for (t = 0; t < 400UL; t++) ServiceTick();
    MotorOff();
    return arm.unwrapped - start;
}

static void JogTest(void)
{
    int32_t d1, d2;
    float vb1, vb2;
    char *p;

    if (mode != MODE_IDLE)  { TxQueue("# J: press S first\r\n"); return; }
    if (!zeroed)            { TxQueue("# J: press Z first (arm centred, pendulum hanging)\r\n"); return; }
    if (!EncHealthy(&arm))  { TxQueue("# J: arm encoder not working\r\n"); return; }

    TxQueue("# JOG: +V ramps 1 -> 8 V until the arm moves, ~15 deg, brake, then back ...\r\n");
    d1 = JogOneWay( 1.0f, DEG_TO_COUNTS(15.0f), &vb1);
    d2 = JogOneWay(-1.0f, (ABS32(d1) > 20) ? ABS32(d1) : DEG_TO_COUNTS(15.0f), &vb2);

    p = msg;
    p = PutStr(p, "# JOG raw counts: +V moved ");  p = PutI32(p, d1);
    p = PutStr(p, " (started at ");                 p = PutF1(p, vb1);
    p = PutStr(p, " V), -V moved ");                p = PutI32(p, d2);
    p = PutStr(p, " (started at ");                 p = PutF1(p, -vb2);
    p = PutStr(p, " V)");
    PutEnd(p); TxQueue(msg);

    if ((d1 > -20) && (d1 < 20))
    {
        TxQueue("# JOG FAIL: arm did not move even at 8 V (67 % duty).\r\n");
        TxQueue("#   Check: 12 V supply ON, B+/B-, M+/M-, R_EN->PE3, L_EN->PE4, RPWM->PB6, LPWM->PB7,\r\n");
        TxQueue("#   BTS7960 VCC + GND, and that the arm turns freely by hand.\r\n");
        return;
    }
    armSign = (d1 > 0) ? 1 : -1;
    TxLine("# ARM SIGN = ", armSign);
    TxLine("#   -> put this in ARM_SIGN_DEFAULT: ", armSign);
    TxQueue("# Now W, hold pendulum upright, tip it towards the side the arm went FIRST:\r\n");
    TxQueue("#   'al' must go POSITIVE. If it goes negative press 2.\r\n");
    TxQueue("# Re-centre the arm, let the pendulum hang, press Z again.\r\n");
}

// =============================================================================
// COMMANDS
// =============================================================================
static void PrintWatch(void)
{
    char *p = msg;
    p = PutStr(p, "# th=");      p = PutF1(p, RAD2DEG(th));
    p = PutStr(p, " al(up)=");   p = PutF1(p, RAD2DEG(al));
    p = PutStr(p, " from_down="); p = PutF1(p, 180.0f - ((al < 0.0f) ? -RAD2DEG(al) : RAD2DEG(al)));
    p = PutStr(p, " thd=");      p = PutF1(p, thd);
    p = PutStr(p, " ald=");      p = PutF1(p, ald);
    p = PutStr(p, " mode=");     p = PutU32(p, mode);
    PutEnd(p); TxQueue(msg);
}

static void HandleCommand(char c)
{
    switch (c)
    {
    case 'Z': case 'z':
        if (mode != MODE_IDLE) { TxQueue("# Z: press S first\r\n"); break; }
        arm.unwrapped = 0;  arm.histIdx = 0;  arm.prev = arm.raw;
        pend.unwrapped = 0; pend.histIdx = 0; pend.prev = pend.raw;
        zeroed = true;
        TxQueue("# ZERO: arm centre = 0, pendulum hanging = 0 (upright = +-180)\r\n");
        break;

    case 'E': case 'e':
        // START: zero here, swing up, catch with LQR, re-swing if it falls
        if (mode != MODE_IDLE) { TxQueue("# E: already running (S to stop)\r\n"); break; }
        if (!EncHealthy(&arm) || !EncHealthy(&pend)) { TxQueue("# E: an encoder is not working (I to check)\r\n"); break; }
        if ((ald > 0.3f) || (ald < -0.3f) || (thd > 0.3f) || (thd < -0.3f))
        {
            TxQueue("# E: wait until the pendulum hangs still, then press E again\r\n");
            break;
        }
        arm.unwrapped = 0;  arm.histIdx = 0;  arm.prev = arm.raw;
        pend.unwrapped = 0; pend.histIdx = 0; pend.prev = pend.raw;
        zeroed = true;
        thC = 0; alC = -HALF_REV; th = 0.0f; al = -3.14159265f; thd = 0.0f; ald = 0.0f;
        TxQueue("# E: zeroed here (arm = centre, pendulum = hanging)\r\n");
        autoSwing = true;
        SwingStart();
        break;

    case 'B': case 'b':
        // hand-catch only: you lift the pendulum, LQR catches at 165 deg
        if (mode != MODE_IDLE) { TxQueue("# B: press S first\r\n"); break; }
        if (!zeroed) { TxQueue("# B: press Z first (or use E)\r\n"); break; }
        if (!EncHealthy(&arm) || !EncHealthy(&pend)) { TxQueue("# B: an encoder is not working\r\n"); break; }
        if (ABS32(thC) >= ENGAGE_TH_COUNTS) { TxQueue("# B: arm too far from centre\r\n"); break; }
        MotorOff();
        autoSwing = false;
        mode = MODE_ARMED; SetLed();
        TxQueue("# HAND-CATCH - lift the pendulum slowly to upright, it will catch at 165 deg\r\n");
        break;

    case 'S': case 's': case ' ':
        GoIdle("# STOP - motor off\r\n", false);
        break;

    case 'J': case 'j':
        JogTest();
        break;

    case 'W': case 'w':
        watch = !watch;
        TxQueue(watch ? "# WATCH ON\r\n" : "# WATCH OFF\r\n");
        break;

    case '1':
        if (mode != MODE_IDLE) break;
        armSign = -armSign;
        TxLine("# arm sign now ", armSign);
        break;

    case '2':
        if (mode != MODE_IDLE) break;
        pendSign = -pendSign;
        TxLine("# pendulum sign now ", pendSign);
        TxLine("#   -> put this in PEND_SIGN_DEFAULT: ", pendSign);
        break;

    case 'F': case 'f':
        ffOn = !ffOn;
        TxQueue(ffOn ? "# FRICTION COMP ON (+3.0 V / -2.1 V)\r\n" : "# FRICTION COMP OFF\r\n");
        break;

    case 'L': case 'l':
        logAlways = !logAlways;
        if (logAlways) TxQueue("# LOG ON (100 Hz)\r\nt_ms,mode,th_mrad,al_mrad,thd_mrad_s,ald_mrad_s,u_mV,duty_pm\r\n");
        else           TxQueue("# LOG OFF\r\n");
        break;

    case 'I': case 'i':
        SensorCheck(&arm);
        SensorCheck(&pend);
        break;

    case 'P': case 'p':
        {
            char *p = msg;
            p = PutStr(p, "# STATUS mode=");  p = PutU32(p, mode);
            p = PutStr(p, " zeroed=");        p = PutU32(p, zeroed ? 1UL : 0UL);
            p = PutStr(p, " armSign=");       p = PutI32(p, armSign);
            p = PutStr(p, " pendSign=");      p = PutI32(p, pendSign);
            p = PutStr(p, " ff=");            p = PutU32(p, ffOn ? 1UL : 0UL);
            p = PutStr(p, " drops a/p=");     p = PutU32(p, arm.dropouts);
            *p++ = '/';                       p = PutU32(p, pend.dropouts);
            p = PutStr(p, " overruns=");      p = PutU32(p, overruns);
            p = PutStr(p, " txdrop=");        p = PutU32(p, txDropped);
            PutEnd(p); TxQueue(msg);
            PrintWatch();
        }
        break;

    default:
        break;
    }
}

static void LogRow(void)
{
    char *p = msg;
    p = PutU32(p, sampleCount);       *p++ = ',';
    p = PutU32(p, mode);              *p++ = ',';
    p = PutI32(p, ToMilli(th));       *p++ = ',';
    p = PutI32(p, ToMilli(al));       *p++ = ',';
    p = PutI32(p, ToMilli(thd));      *p++ = ',';
    p = PutI32(p, ToMilli(ald));      *p++ = ',';
    p = PutI32(p, ToMilli(uV));       *p++ = ',';
    p = PutI32(p, dutyOut);
    PutEnd(p); TxQueue(msg);
}

// =============================================================================
// MAIN
// =============================================================================
int main(void)
{
    HW_Init();
    EncStartup(&arm);
    EncStartup(&pend);
    SetLed();

    UARTSendBlocking("\r\n# FURUTA SWING-UP + BALANCE v3.1 | LQR K=[-15.05 -193.56 -7.07 -11.36] V/rad | 1 kHz\r\n");
    UARTSendBlocking(arm.present  ? "# arm encoder OK (PB2/PB3)\r\n"  : "# WARNING: arm encoder not answering (PB2/PB3)\r\n");
    UARTSendBlocking(pend.present ? "# pendulum encoder OK (PA6/PA7)\r\n" : "# WARNING: pendulum encoder not answering (PA6/PA7)\r\n");
    UARTSendBlocking("# Arm limit +-135 deg | engage >= 165 deg from hanging | release < 150 deg\r\n");
    UARTSendBlocking("# Arm centred + pendulum hanging still, then:\r\n");
    UARTSendBlocking("#   E = START (swing up + LQR)   L = log on/off   S or space = STOP\r\n");
    UARTSendBlocking("# Other: B hand-catch | F friction comp | W watch | J jog | Z zero | I sensors | P status | 1/2 flip signs\r\n");
    UARTSendBlocking("# Signs: arm +1, pendulum -1 (from the J/W test)\r\n");

    while (1)
    {
        ServiceTick();
        Control();

        while (UARTCharsAvail(UART0_BASE))
        {
            HandleCommand((char)UARTCharGetNonBlocking(UART0_BASE));
        }

        if (logAlways && ((sampleCount % LOG_DIV) == 0UL))
        {
            LogRow();
        }
        if (watch && ((sampleCount % 200UL) == 0UL))
        {
            PrintWatch();
        }

        TxPump();
        if (TimerIntStatus(TIMER0_BASE, false) & TIMER_TIMA_TIMEOUT) overruns++;
    }
}
