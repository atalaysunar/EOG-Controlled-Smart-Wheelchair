# Testing and Results

All tests were carried out indoors on the assembled prototype under supervision.

## 1. Forward speed control

| Item | Detail |
|---|---|
| Objective | Straight-line motion at the target speed, without left/right drift |
| Method | `f` command; filtered wheel speeds and PWM logged over serial every 500 ms; serial plotter trace |
| Target | 2.0 km/h ≈ 5.05 ticks/s per wheel |
| Result | Both wheels converge to and track the target. The drift seen with a single shared PWM value was eliminated. |

![Serial plotter trace](../images/serial_plotter_speed_trace.png)

> **TBD:** a logged CSV of a full run (speed vs. time for both wheels) would allow plotting settling time and steady-state error.

## 2. 90° turn control

| Item | Detail |
|---|---|
| Objective | Repeatable 90° pivot turns |
| Method | `r` / `l` commands; the firmware prints the measured yaw change at the end of each turn |
| Calibration | A yaw threshold of 90° over-rotated the chair. A threshold of 70° gave about 90° of physical rotation. |
| Result | Turns ended at about 90° and were repeatable across consecutive commands (functional observation) |

> **TBD:** record the yaw value printed after each turn ("R Done. Aci: ...") over several trials, plus the physically measured angle, to report mean error and spread.

## 3. Stop behaviour

| Item | Detail |
|---|---|
| Software stop | PWM = 0 + driver EN toggled for 100 ms. Repeatable stop under load (PWM = 0 alone was not reliable). |
| Hardware emergency stop | NC button in series with the driver supply, pressed while moving at operating speed |
| Result | Motor supply was cut immediately and motion stopped on every actuation |

## 4. Mechanical load test

110 kg static load (65 kg user + platform, battery and electronics), motors disabled, level surface. No permanent deformation or structural failure. Details in [mechanical_design.md](mechanical_design.md#load-test).

## 5. EOG classification (system context, developed by a teammate)

Four classes: Neutral, Left, Right, Long-Blink. Event-based hold-out split (197 test windows):

![Confusion matrix](../images/ai_confusion_matrix.png)

| Class | Precision | Recall | F1 | Support |
|---|---|---|---|---|
| Neutral | 1.000 | 1.000 | 1.000 | 61 |
| Left | 0.867 | 0.975 | 0.918 | 40 |
| Right | 1.000 | 0.920 | 0.958 | 25 |
| Long-Blink | 0.971 | 0.930 | 0.950 | 71 |
| Macro avg | 0.959 | 0.956 | 0.956 | 197 |

Accuracy was 95.9% (94.4% mean over 5 folds). No Neutral window was misclassified, so no command is issued while the user is at rest. The main remaining error is Long-Blink classified as Left (5 cases). The training data came from a single subject.

## 6. End-to-end latency

The measured delay from a completed processing window to the command byte being sent was **810 ± 35 ms**. Classifier inference is under 1 ms. Most of the latency comes from gesture windowing and 3-vote majority stabilisation, which trade latency for command stability.

The proposal target of < 400 ms was **not met**. It can be reduced by shortening the window or the voting depth, at some cost in stability.
