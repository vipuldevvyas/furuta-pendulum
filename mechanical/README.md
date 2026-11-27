# Mechanical design

<img src="../matlab/report/figs/sketch_light.png" width="300" align="right" alt="Furuta pendulum sketch">

## Layout

- **Base:** the gearmotor stands vertically; its output shaft is the arm's rotation axis (θ).
- **Arm:** a hub clamped to the output shaft carries a horizontal axle out to the pendulum pivot, L_r = 78.5 mm from the motor axis.
- **Pendulum pivot:** a bearing on the end of the arm axle; the pendulum rod is fixed to the rotating side.
- **Encoders:** AS5600 #1 sits under the motor shaft's diametric magnet; AS5600 #2 sits at the pendulum pivot, facing a magnet on the pendulum's axle. Target air gap ~1–2 mm, magnet centred to ±0.25 mm.
- **Pendulum:** a 6 mm rod, 135 mm long, pivoting at one end.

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

- Mass of the bearing, magnet and screws at the pendulum pivot (adds to J_r and slightly to J_p). The free-swing test (predicted period 0.602 s) will tell us how much this matters.
- Gearbox backlash.

## CAD

> 📐 SolidWorks parts / assembly and STEP exports go in [`cad/`](cad/).
