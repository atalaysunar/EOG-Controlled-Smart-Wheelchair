# Hardware

![Electronics layout under the chassis](../images/electronics_layout_under_chassis.jpg)

## Components

| Subsystem | Component | Notes |
|---|---|---|
| EOG sensing | Ag/AgCl electrodes (5) | Horizontal montage + reference, disposable |
| EOG front-end | MaM Sense EOG analog front-end | Gain 21, 35 Hz low-pass |
| Acquisition | ESP32-S3 development board | 12-bit ADC, EOG input on GPIO34, USB serial to PC |
| Inference | PC | Python / scikit-learn |
| Motion control | Arduino Uno | |
| Motor drivers | 2× BTS7960 H-bridge | 43 A peak, thermal shutdown |
| Motors | 2× MY1016Z 250 W brushed geared DC motor | 24 V nominal, run at 12 V via PWM; 17 mm output shaft; chain and sprocket drive |
| Speed feedback | 2× incremental encoder disc, 16 ticks/rev | Mounted on the wheel hub, so it measures wheel speed directly |
| Heading feedback | MPU6050 6-axis IMU | Yaw used for turns (MPU6050_light library) |
| Battery | 12 V 24 Ah gel (sealed lead-acid) | |
| Power wiring | 10 mm² copper, MC4 connectors, heat-shrink | Sized for ≈ 60 A worst-case peak |
| Protection | 50 A automotive fuse, NC emergency-stop button | E-stop in series with the motor-driver supply |

## Bill of materials and cost

| # | Component | Qty | Total (TL) |
|---|---|---|---|
| 1 | Ag/AgCl EOG electrodes | 5 | 200 |
| 2 | MaM Sense EOG analog front-end | 1 | 2,500 |
| 3 | ESP32-S3 development board | 1 | 1,000 |
| 4 | Arduino board | 1 | 1,500 |
| 5 | MPU6050 IMU module | 1 | 250 |
| 6 | Wheel encoder | 2 | – |
| 7 | BTS7960 motor driver | 2 | 1,000 |
| 8 | MY1016Z 250 W geared DC motor | 2 | – |
| 9 | 12 V battery | 1 | 1,750 |
| 10 | 10 mm² copper power cable | ~2 m | – |
| 11 | MC4 connector set | 1 | 50 |
| 12 | 50 A fuse + holder | 1 | 50 |
| 13 | NC emergency-stop button | 1 | 250 |
| 14 | Wiring / connectors (misc.) | 1 set | 1,000 |
| | **Total** | | **9,550** |

Items marked "–" have no cost entered in the procurement records. TÜBİTAK support covered 9,000 TL.

## Arduino pin map

| Function | Pin |
|---|---|
| Left driver enable (EN1) | D8 |
| Left motor RPWM | D9 |
| Left motor LPWM | D10 |
| Right driver enable (EN2) | D7 |
| Right motor RPWM | D5 |
| Right motor LPWM | D6 |
| Left encoder | D2 (external interrupt, falling edge, internal pull-up) |
| Right encoder | D3 (external interrupt, falling edge, internal pull-up) |
| MPU6050 SDA | A4 |
| MPU6050 SCL | A5 |
| MPU6050 VCC / GND | 5 V / GND |
| PC command link | USB serial, 9600 baud |

## Wiring diagram

```mermaid
flowchart LR
    subgraph POWER[12 V power domain]
        BAT[12 V 24 Ah<br/>gel battery] --> FUSE[50 A fuse]
        FUSE --> ESTOP[NC emergency stop]
        ESTOP --> DL[BTS7960 LEFT]
        ESTOP --> DR[BTS7960 RIGHT]
        DL --> ML[MY1016Z LEFT]
        DR --> MR[MY1016Z RIGHT]
    end

    subgraph CTRL[Arduino]
        D8[D8 EN1] --> DL
        D9[D9 RPWM] --> DL
        D10[D10 LPWM] --> DL
        D7[D7 EN2] --> DR
        D5[D5 RPWM] --> DR
        D6[D6 LPWM] --> DR
        D2[D2 INT]
        D3[D3 INT]
        I2C[A4 SDA / A5 SCL]
    end

    EL[Left wheel encoder] --> D2
    ER[Right wheel encoder] --> D3
    IMU[MPU6050] <--> I2C
    PC[PC] -- USB serial 9600 --> CTRL
```

Wire the motor domain in 10 mm² copper with MC4 terminations. Route the encoder and EOG leads away from the motor cables (see [EMI notes](#emi-and-grounding)).

## Power and safety

- **Emergency stop:** a normally-closed button is wired in series with the motor-driver supply. Pressing it cuts motor power independently of the firmware, classifier and serial links (Category-0 stop).
- **Fuse:** 50 A automotive fuse on the supply, rated below the 10 mm² conductor limit.
- **Driver enable lines:** used by the firmware for a deterministic stop (see [control_system.md](control_system.md#36-stop-routine-and-command-handling)).

## EMI and grounding

Switching of the motor stage coupled noise into the encoder lines and into the µV-level EOG signal. The measures applied were:

- Encoder wiring re-routed away from motor power leads where possible, plus a 20 ms firmware debounce
- Single-point (star) grounding
- Twisted/shielded EOG leads routed away from motor wiring
- Physical separation of the low-voltage acquisition electronics from the motor electronics

> The thesis design also specifies galvanic isolation between the motor and acquisition domains (separate regulated supplies, opto-isolated control lines). Whether this was fully built into the final prototype is not documented, so it is not listed as an implemented feature.
