# References

## Furuta pendulum and swing-up

1. K. Furuta, M. Yamakita, S. Kobayashi, "Swing-up control of inverted pendulum using pseudo-state feedback," *Proc. IMechE, Part I: J. Systems and Control Engineering*, vol. 206, no. 4, pp. 263–269, 1992. The original rotary pendulum paper.
2. K. J. Åström, K. Furuta, "Swinging up a pendulum by energy control," *Automatica*, vol. 36, no. 2, pp. 287–295, 2000. The energy-pumping law our swing-up builds on (§1.9).
3. B. S. Cazzolato, Z. Prime, "On the dynamics of the Furuta pendulum," *Journal of Control Science and Engineering*, vol. 2011, Article ID 528341, 2011. Full nonlinear equations including the pendulum inertia tensor; we use the same structure (J_p, J_ax terms).
4. M. F. Hamza, H. J. Yap, I. A. Choudhury, A. I. Isa, A. Y. Zimit, T. Kumbasar, "Current development on using Rotary Inverted Pendulum as a benchmark for testing linear and nonlinear control algorithms," *Mechanical Systems and Signal Processing*, vol. 116, pp. 347–369, 2019. A survey of control methods on this plant.
5. Quanser, *Rotary Inverted Pendulum / QUBE-Servo laboratory workbooks*. The standard teaching rig and a good sanity check for parameter magnitudes.

## Control theory

6. A. E. Bryson, Y.-C. Ho, *Applied Optimal Control*. Hemisphere, 1975. LQR and the weight-selection rule used in §1.7.
7. G. F. Franklin, J. D. Powell, M. L. Workman, *Digital Control of Dynamic Systems*, 3rd ed. Addison-Wesley, 1998. ZOH discretisation and discrete LQR.
8. K. Ogata, *Modern Control Engineering*, 5th ed. Prentice Hall, 2010. State space, controllability, pole placement.
9. B. Armstrong-Hélouvry, P. Dupont, C. Canudas de Wit, "A survey of models, analysis tools and compensation methods for the control of machines with friction," *Automatica*, vol. 30, no. 7, pp. 1083–1138, 1994. Coulomb/stiction modelling and feed-forward compensation (§1.11).

## Datasheets and software

10. Texas Instruments, *Tiva™ TM4C123GH6PM Microcontroller Data Sheet* (SPMS376). I2C, PWM, GPIO electrical limits (V_OH, 5 V tolerance).
11. Texas Instruments, *TivaWare™ Peripheral Driver Library User's Guide* (SPMU298). The driverlib API used throughout the firmware.
12. Texas Instruments, *EK-TM4C123GXL LaunchPad User's Guide* (SPMU296). Header pinout, on-board ICDI, R9/R10 links.
13. ams OSRAM, *AS5600 Position Sensor Data Sheet*. Register map (RAW ANGLE 0x0C, STATUS 0x0B, AGC 0x1A), 3.3 V supply mode, magnet requirements.
14. Infineon, *BTS7960 High Current PN Half Bridge Data Sheet*. Logic thresholds, PWM limits, the half-bridge used twice in the module.
15. MathWorks, *Control System Toolbox* documentation: `c2d`, `dlqr`, `ctrb`.
