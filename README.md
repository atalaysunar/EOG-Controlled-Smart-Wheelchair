# EOG-Controlled AI-Assisted Smart Wheelchair

Hands-free wheelchair control using **electrooculography (EOG)**: voluntary eye movements are classified into commands, and a closed-loop motion controller drives a differential-drive wheelchair.

Graduation thesis project, Department of Mechatronics Engineering, Yıldız Technical University (Istanbul), June 2026. Supported by TÜBİTAK.

![Prototype](images/prototype_overview.png)

> **Academic prototype.** This is not a certified medical or assistive device. It was tested indoors at low speed under supervision.

---

## System overview

The system uses a three-tier architecture:

| Tier | Hardware | Role |
|---|---|---|
| 1. Signal acquisition | Ag/AgCl electrodes, MaM Sense EOG front-end, ESP32-S3 | Amplify and digitize the EOG signal and stream it over USB serial |
| 2. AI classification | PC (Python, scikit-learn) | Signal processing, feature extraction, MLP classification into 4 states |
| 3. Motion control | Arduino, 2× BTS7960, 2× MY1016Z motors, wheel encoders, MPU6050 | Closed-loop speed control, closed-loop 90° turns, deterministic stop |

```mermaid
flowchart LR
    A[Eye movement] --> B[Ag/AgCl electrodes]
    B --> C[MaM Sense AFE<br/>G = 21, LPF 35 Hz]
    C --> D[ESP32-S3<br/>12-bit ADC]
    D -- USB serial --> E[PC<br/>pre-processing + MLP]
    E -- "serial: f / r / l" --> F[Arduino<br/>motion controller]
    F -- PWM + EN --> G[BTS7960 drivers]
    G --> H[MY1016Z motors<br/>chain drive]
    H --> I[Wheels]
    I -- encoder ticks --> F
    J[MPU6050 yaw] --> F
    K[NC emergency stop] -. cuts driver supply .-> G
```

**Command states:** Neutral (no action), Left (90° left turn), Right (90° right turn), Long-Blink (forward/stop toggle).

---

## My contribution (Atalay Sunar)

This was a three-person team project. My responsibilities were:

- **Motion-control firmware** for the Arduino ([`firmware/motor_control`](firmware/motor_control/motor_control.ino)): per-wheel closed-loop speed control, MPU6050-based turning, encoder noise filtering, command debouncing, and the deterministic stop routine
- **Control design and tuning**: identifying that one P gain per wheel was enough on the real hardware, plus empirical calibration of the turn angle
- **Dynamic modelling and simulation** in MATLAB/Simulink: longitudinal plant model, PID design, and trajectory simulations
- **Engineering calculations**: driving force, motor torque, battery runtime, and power-cable sizing
- **Mechanical design and assembly** of the drive platform

The EOG classification pipeline (MLP) was developed by a teammate. It is described here only as system context; its code is not part of this repository.

---

## Key results

| Area | Result |
|---|---|
| Speed control | Each wheel is regulated independently to 2.0 km/h (≈ 5.05 encoder ticks/s). This removed the left/right drift seen with a shared PWM value. |
| Turning | Repeatable pivot turns of about 90°, closed on MPU6050 yaw. The yaw threshold of 70° was calibrated empirically. |
| Stop | PWM cut plus driver-enable toggling gives a repeatable stop under load. A hardwired NC emergency stop works independently of the software. |
| Load test | The wooden platform carried the 110 kg design load without permanent deformation. |
| AI classifier (teammate) | 95.9% accuracy on a held-out set (94.4% mean over 5 folds). All 61 Neutral windows were classified correctly. |
| Latency | 810 ± 35 ms end-to-end (target was < 400 ms; see [testing](docs/testing.md)) |

Details: [Control System](docs/control_system.md) · [Hardware](docs/hardware.md) · [Mechanical Design](docs/mechanical_design.md) · [Testing](docs/testing.md)

---

## Repository structure

```text
├── README.md
├── firmware/
│   ├── motor_control/motor_control.ino   # final firmware (V8.2)
│   └── archive/motor_control_v8_1/       # earlier version, larger command set
├── docs/
│   ├── control_system.md                 # model, simulation, firmware controller
│   ├── hardware.md                       # components, BOM, pin map, wiring
│   ├── mechanical_design.md              # force, torque, battery, cable sizing
│   └── testing.md                        # test methods and results
└── images/
```

---

## Running the firmware

1. Install the Arduino IDE and the **MPU6050_light** library (Library Manager).
2. Open `firmware/motor_control/motor_control.ino` and upload it to an Arduino Uno wired as shown in [hardware.md](docs/hardware.md#arduino-pin-map).
3. **Lift the drive wheels off the ground** for first tests.
4. Open the Serial Monitor at **9600 baud**. Keep the chair still for about 2 s during the IMU calibration at power-on.
5. Send commands:

| Command | Action |
|---|---|
| `f` | Start closed-loop forward motion; send again to stop |
| `r` | Stop, then turn 90° right |
| `l` | Stop, then turn 90° left |

While driving forward, the firmware prints the filtered wheel speeds (ticks/s) and PWM values every 500 ms.

---

## Limitations

- The PC is needed for inference, so the system is not yet portable.
- The classifier was trained on data from a single subject.
- Turn accuracy was confirmed by observation only. No logged yaw-error statistics exist yet.
- Turning is a blocking loop, so only `f` (cancel) is read during a turn.
- The platform is made of wood (an aluminium chassis is planned future work).

## Team

- Atalay Sunar
- İlayda Sarıkoca
- Çağlayan Emekli

Supervisor: **Prof. Dr. Erhan Akdoğan**, Yıldız Technical University

## License

MIT, see [LICENSE](LICENSE).
