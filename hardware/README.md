# Hardware

## Bill of materials

| Qty | Part | Role |
|---|---|---|
| 1 | **TI EK-TM4C123GXL LaunchPad** (TM4C123GH6PM, 80 MHz Cortex-M4F) | controller, USB debug + virtual COM |
| 1 | **BTS7960 dual half-bridge module** ("IBT-2", 43 A) | motor driver |
| 1 | **12 V DC gearmotor** with built-in gearbox (≈ 367 rpm no-load, R = 17.5 Ω) | arm actuator |
| 2 | **AS5600 magnetic encoder module** + diametric magnet | arm angle, pendulum angle (12-bit, 4096 counts/rev) |
| 1 | 12 V DC supply | motor power |
| 1 | breadboard + jumper wires | common ground and distribution |
| 2+ | 10 µF and 100 µF electrolytic capacitors | local decoupling at each encoder |
| 1 | 6 mm rod, 135 mm, 27 g | pendulum |
| — | arm and hub parts (see [`mechanical/`](../mechanical/)) | rotary arm, pendulum pivot with bearing |

## Why these parts

**TM4C123 LaunchPad**
- Hardware FPU, so the LQR and energy math run in float at 1 kHz with lots of headroom.
- **Four I2C modules.** Both AS5600s are stuck at address 0x36, and separate buses remove the need for a multiplexer. Both are read in parallel.
- Hardware PWM generators (20 kHz, above hearing) and general-purpose timers for a jitter-free 1 kHz tick.
- On-board debugger and USB virtual COM port, so one cable gives flash, debug and logging.

**AS5600 magnetic encoders**
- Contactless, 12-bit absolute angle (0.088°), no index search at power-up.
- Cheap and small enough to sit on the pendulum pivot at the arm tip.
- Trade-off: I2C at 100 kHz limits the rate to ~1–2 kHz per bus (fine for a 1 kHz loop). The quantisation (0.088°) sets the velocity-noise floor, so the firmware uses a 20 ms differencing window.

**BTS7960**
- Massive current headroom (the motor stalls at ~0.7 A), so the driver never limits torque or heats up.
- Separate RPWM/LPWM inputs and enables, so drive both ways, coast and brake are all available.
- Accepts 3.3 V logic (at reduced margin when its VCC is 5 V, see below).

**12 V gearmotor**
- About 81 mN·m stall torque at the output against a pendulum that needs ~18 mN·m to hold horizontal (m_p·g·l_p): plenty of authority.
- Fully characterised on the bench (see [motor characterisation](../docs/02_motor_characterisation.md)), because no trustworthy datasheet exists.
- Trade-off: gearbox Coulomb friction (11 mN·m bare, more once assembled) and stiction. The controller handles these with feed-forward and an adaptive swing-up.

## Wiring

> ⚠️ **Do not change pins.** The firmware, tests and docs all assume this map. Header positions are for the EK-TM4C123GXL; the pin names printed on the board's silkscreen are the final word.

### Motor driver (BTS7960)

| BTS7960 pin | Connects to | LaunchPad header | Notes |
|---|---|---|---|
| RPWM | **PB6** (M0PWM0) | J2 pin 7 | 20 kHz PWM, +V direction |
| LPWM | **PB7** (M0PWM1) | J2 pin 6 | 20 kHz PWM, −V direction |
| R_EN | **PE3** | J3 pin 9 | high = enabled |
| L_EN | **PE4** | J1 pin 5 | high = enabled |
| R_IS, L_IS | not connected | | current sense unused |
| VCC | **VBUS (5 V)** | J3 pin 1 | logic supply of the module |
| GND | **GND** | J2 pin 1 / J3 pin 2 | **must** be common with the LaunchPad |
| B+ | 12 V supply + | | motor power |
| B− | 12 V supply − | | joins the common ground on the module |
| M+ / M− | motor terminals | | swapping them flips the arm sign |

### Arm encoder: AS5600 #1, on the motor shaft (I2C0)

| AS5600 | Connects to | LaunchPad header |
|---|---|---|
| VCC | **3.3 V** | J1 pin 1 |
| GND | **GND** | J2 pin 1 |
| SCL | **PB2** | J2 pin 2 |
| SDA | **PB3** | J4 pin 3 |
| DIR | **GND** | never leave it floating |
| OUT, GPO | not connected | |

### Pendulum encoder: AS5600 #2, at the pendulum pivot (I2C1)

| AS5600 | Connects to | LaunchPad header |
|---|---|---|
| VCC | **3.3 V** | J1 pin 1 |
| GND | **GND** | J2 pin 1 / J3 pin 2 |
| SCL | **PA6** | J1 pin 9 |
| SDA | **PA7** | J1 pin 10 |
| DIR | **GND** | |
| OUT, GPO | not connected | |

### Other

| Signal | Pin | Use |
|---|---|---|
| UART0 TX/RX | PA1/PA0 (via USB) | 115200 8N1 to PuTTY |
| LEDs | PF1 red, PF2 blue, PF3 green | mode indicator |

## Grounding: read this

```
               12 V supply (−) ───────────── BTS7960 B− ─┐
                                                          │  (B− and GND are tied on the module)
  LaunchPad GND ───── breadboard GND rail ───── BTS7960 GND
                            │       │
                            │       └──── AS5600 #1 GND  (short, direct)
                            └──────────── AS5600 #2 GND  (short, direct, runs through the arm)
```

1. **One common ground.** LaunchPad GND, BTS7960 logic GND, the supply's negative (via B−) and both encoders must all meet. Without it, PWM and I2C levels have no reference.
2. **Motor current never flows through the logic ground wires.** Motor current goes supply → B+ → bridge → B− → supply. Keep those wires heavy and short, and away from the I2C wires.
3. **Decouple at the sensor, not at the board.** 10 µF (+ 100 µF if available) directly across VCC/GND at each AS5600. We measured 3.3 V at the LaunchPad but only 2.5–2.9 V at a sensor on long breadboard wires, and the chip stops answering below ~3.0 V.
4. **Measure VCC at the sensor pins** with the motor running; it must stay ≥ 3.0 V.

## Things that bit us (electrical)

- **VBUS powers BTS7960 VCC.** With 5 V logic supply, the module's input-high threshold is near the TM4C's guaranteed V_OH (2.4 V). It works on this build. If the driver ever ignores commands, the fallback is pull-ups to 5 V and open-drain outputs.
- **PB0/PB1 and PD4/PD5 are not 5 V tolerant.** Don't use them for anything 5 V.
- **PB6/PB7 are tied to PD0/PD1** on the LaunchPad via 0 Ω resistors R9/R10, so I2C3 on PD0/PD1 is off-limits while PB6/PB7 drive the motor.
- **I2C2 (PE4/PE5) collides with L_EN on PE4**, which is why the pendulum went to I2C1.
- **AS5600 in 3.3 V mode** needs its VDD5V and VDD3V3 pins tied together (most modules already do this).
- **Pendulum encoder wiring crosses a rotating joint.** Use continuous wires, twist SCL with GND, add strain relief at the sensor and a slack loop at the base. The ±135° arm limit exists partly to protect these wires. A slip ring would remove the problem entirely.

## Power budget

| Load | Current |
|---|---|
| Motor, no load / stall | 0.05–0.09 A / 0.69 A at 12 V |
| LaunchPad | ~30–50 mA from USB |
| 2 × AS5600 | ~6.5 mA each (3.3 V) |
| BTS7960 logic | a few mA from VBUS |

A 12 V / 1 A supply is enough for the motor. Everything else runs from USB.
