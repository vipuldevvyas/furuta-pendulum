# Mechanical design

<img src="../docs/images/rig.jpg" width="360" align="right" alt="The assembled rig">

## Layout

All structural parts are 3D-printed and modelled in SolidWorks (see [CAD](#cad)).

- **Base:** a cylindrical printed housing holds the gearmotor vertically; its output shaft comes up through the lid and is the arm's rotation axis (θ).
- **Arm (rotating yoke):** a printed yoke on the motor shaft with two bearing housings. A steel axle runs through two ball bearings out to the pendulum, L_r = 78.5 mm from the motor axis.
- **Pendulum:** a 6 mm steel rod hanging from the end of the axle, pivoting at one end.
- **Encoders:** AS5600 #1 reads a diametric magnet on the motor shaft. AS5600 #2 is mounted on the yoke at the far end of the pendulum axle, so it turns with the arm and its four wires cross the rotating joint. Target air gap ~1–2 mm, magnet centred to ±0.25 mm.

<br clear="right">

<img src="../matlab/report/figs/sketch_light.png" width="260" align="right" alt="Furuta pendulum sketch">

## Mass properties

The arm parts come from the SolidWorks model; the pendulum was weighed and measured.

| Quantity | Value | Source |
|---|---|---|
| L_r, motor axis → pendulum pivot | 0.0785 m | axle length |
| m_r, arm (upper part 30 g + axle 15.7 g) | 45.7 g | SolidWorks + rod |
| J_arm, arm about motor axis | 5.25×10⁻⁵ kg·m² (201.86 + 322.84 g·cm²) | SolidWorks I_yy + axle |
| J_m, gearmotor at output shaft | 0.81×10⁻⁴ kg·m² | spin-up test |
| m_p, pendulum rod | 27 g | scale |
| L_p / l_p, length / pivot → CoM | 0.135 / 0.0675 m | ruler (pivot at rod end) |
| J_p, pendulum about pivot | 1.64×10⁻⁴ kg·m² | m(L²/12 + r²/4) + m·l_p² |
| m_p·L_r·l_p, coupling | 1.43×10⁻⁴ kg·m² | derived |

These feed [`matlab/furuta_params.m`](../matlab/furuta_params.m).

## Design choices

- **Short arm, light pendulum.** A 78.5 mm arm keeps J_r small, so the motor can accelerate the pivot hard. The pendulum's falling time constant (82 ms) stays slow enough for a 1 kHz loop with a 20 ms velocity filter.
- **Pivot at the rod end** maximises l_p for a given rod and lowers the unstable pole, which makes it easier to balance.
- **Direct drive from the gearmotor output:** no belts or extra gears. The only backlash is inside the motor's gearbox (measuring it is on the to-do list).
- **±135° travel** instead of continuous rotation, because the pendulum encoder's wires run across the joint. A slip ring would allow full rotation (future upgrade).

## Not yet accounted for

- **The pendulum's bend and the bearing at its tip.** The model treats the pendulum as a straight 27 g, 135 mm rod pivoting at one end. On the rig the rod is bent where it meets the axle and carries a ball bearing at its lower end. If that bearing isn't in the 27 g, the tip mass raises l_p and could roughly double J_p, which slows the unstable pole and changes the LQR gains. To do: weigh the complete pendulum, measure its CoM by balancing it on an edge, and check the free-swing period (model: 0.602 s), then rerun `design_lqr`.
- Mass of the magnet and screws at the pendulum axle (adds to J_r).
- Gearbox backlash.

## CAD

SolidWorks parts in [`cad/`](cad/):

| File | Part |
|---|---|
| `BottomBase.SLDPRT` | cylindrical base / motor housing |
| `DiscPart.SLDPRT` | disc part of the base |
| `UpperNewPart.SLDPRT` | rotating yoke: motor-shaft hub, two bearing housings for the pendulum axle, encoder mount |

> 📐 Assembly file coming. STEP exports welcome for people without SolidWorks.
