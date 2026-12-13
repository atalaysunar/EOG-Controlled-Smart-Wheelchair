# Control System

This document covers the motion-control layer: the dynamic model and simulation used during design, and the controller actually deployed on the Arduino.

## 1. Control architecture

```mermaid
flowchart TD
    CMD[Serial command<br/>f / r / l] --> PARSE[Command layer<br/>filter + 300 ms debounce]
    PARSE -->|f| FWD[Forward speed control<br/>per-wheel P loop, 10 Hz]
    PARSE -->|r / l| TURN[Turn control<br/>MPU6050 yaw loop]
    PARSE -->|f while moving| STOP[Hard stop<br/>PWM = 0 + EN toggle]
    FWD --> DRV[BTS7960 drivers]
    TURN --> DRV
    STOP --> DRV
    ENC[Wheel encoders<br/>16 ticks/rev] --> FWD
    IMU[MPU6050] --> TURN
```

The firmware has four layers:

1. **Command layer**: accepts only `f`, `r`, `l`. Ignores any other byte, and ignores a repeated character arriving within 300 ms.
2. **Forward-motion layer**: two independent closed-loop speed controllers, one per wheel, both tracking the same target.
3. **Turning layer**: pivot turn closed on MPU6050 yaw.
4. **Safety/stop layer**: deterministic stop by combining PWM removal with motor-driver enable toggling.

## 2. Design phase: dynamic model and simulation

### 2.1 Longitudinal model

Newton's second law along the direction of motion:

$$F_{drive} - F_{resist} = m\,\frac{dv}{dt}$$

$$F_{resist} = m g \sin\alpha + \mu m g \cos\alpha + b v$$

With m = 110 kg, g = 9.81 m/s², α = 5°, μ = 0.02 and an assumed viscous coefficient b = 5 N·s/m:

$$F_{resist} = 94.0 + 21.5 + 5v = 115.5 + 5v \ \text{N}$$

$$\frac{dv}{dt} = \frac{1}{110}F_{drive} - 1.05 - 0.045\,v$$

Treating the constant disturbance as compensated by the controller gives the linear plant:

$$G(s) = \frac{V(s)}{F_{drive}(s)} = \frac{1/m}{s + b/m} = \frac{0.00909}{s + 0.045}$$

### 2.2 PID design (simulation)

A PID controller $C(s) = K_p + K_i/s + K_d s$ was tuned by trial and error in MATLAB/Simulink.

| Kp | Ki | Kd |
|---|---|---|
| 6 | 3 | 1 |

$$\frac{V(s)}{V_{ref}(s)} = \frac{(6 + 3/s + s)\cdot 0.00909}{s + 0.045 + (6 + 3/s + s)\cdot 0.00909}$$

### 2.3 Simulation results

Step command v_ref = 0.3 m/s with a turning manoeuvre ω = 0.6 rad/s between t = 6 s and t = 10 s:

![Step response](../images/sim_step_response.png)

The linear velocity reaches 0.3 m/s without overshoot and settles in about 2 s. The angular velocity follows the 0.6 rad/s reference without oscillation.

Planar trajectory from integrating ẋ = v cos θ, ẏ = v sin θ, θ̇ = ω:

![Trajectory with turn](../images/sim_trajectory_turn.png)

Sustained combined linear and angular command (closed elliptical path, no drift):

![Elliptical trajectory](../images/sim_trajectory_ellipse.png)

## 3. Deployed controller (Arduino firmware V8.2)

### 3.1 Why the deployed controller differs from the simulation

The simulation treats the chair as one rigid body. On the real prototype, a single shared PWM value made the chair **drift to one side**, because the two motors and drivetrains are not identical. The final design therefore regulates **each wheel independently** towards the same target speed.

A full PID was also tested on the hardware. The I and D terms made the response harder to tune and less stable, so the deployed controller uses **only a proportional gain**. The simulation PID remains the design reference for the intended body-level behaviour.

### 3.2 Speed reference

The target speed is 2.0 km/h (≈ 0.556 m/s). It is converted to an encoder tick rate:

$$f_{target} = \frac{v_{target}}{\pi D}\cdot N_{ticks} = \frac{0.556}{\pi \cdot 0.56}\cdot 16 \approx 5.05 \ \text{ticks/s}$$

```cpp
float hedefTikSn() {
  float hiz_ms = HEDEF_HIZ_KMH / 3.6;
  float cevre = PI * TEKER_CAP_M;
  return (hiz_ms / cevre) * ENC_TIK_DEVIR;
}
```

### 3.3 Speed measurement

The encoder has only 16 ticks per revolution (22.5° per tick, ≈ 110 mm of travel). So instead of counting ticks in a fixed window, the firmware measures the **time between consecutive ticks** in the interrupt routine and uses its reciprocal:

$$f_{ticks} = \frac{1}{T_{tick}}$$

This gives much better resolution at low speed.

The encoder lines run close to the motor power cables, so two protections were added:

| Protection | Value | Purpose |
|---|---|---|
| Tick debounce | 20 ms | Reject spurious double triggers from motor switching noise |
| Stall timeout | 800 ms | Report 0 speed if no tick arrives, instead of a stale value |
| Exponential filter α | 0.4 | Smooth the instantaneous tick rate |

$$\hat{f}[k] = (1-\alpha)\,\hat{f}[k-1] + \alpha\, f[k]$$

### 3.4 Per-wheel control law

Every 100 ms (10 Hz), for each wheel:

$$PWM[k] = \text{clamp}\big(PWM[k-1] + K_p\,(f_{target} - \hat{f}[k]),\ 55,\ 200\big), \qquad K_p = 1.5$$

```cpp
solPWM += KP * (hedef - solHizF);
sagPWM += KP * (hedef - sagHizF);
```

Because each update **adds onto the previous duty cycle**, a persistent error keeps moving the PWM until the error disappears. The loop therefore acts like a discrete integrator on the speed error, with a single tunable gain and essentially zero steady-state error.

| Parameter | Value |
|---|---|
| Kp | 1.5 |
| Loop period | 100 ms |
| Start-up PWM | 90 / 255 |
| PWM limits | 55 – 200 / 255 |

Serial-plotter trace from a forward-motion bench test (left/right wheel signals):

![Serial plotter trace](../images/serial_plotter_speed_trace.png)

After the controller settles, the two wheels track each other closely. The small oscillations come from the proportional-only correction.

### 3.5 Turning control

Open-loop turns based on wheel kinematics were unreliable because of wheel slip and floor variation. Turns are therefore closed on the **MPU6050 yaw angle**:

1. Disable the forward loop and encoders, stop the motors, wait 200 ms.
2. Store the current yaw as the reference.
3. Drive the wheels in opposite directions at a fixed PWM of 80 (pivot turn).
4. Stop when |yaw − reference| ≥ 70° or after a 3 s timeout. Sending `f` cancels the turn.

**Turn-angle calibration:** the physical target is 90°. With the threshold set to 90°, the chair over-rotated. Through repeated trials, a measured yaw change of **70°** was found to give a physical turn of about 90°. The likely cause is the chair continuing to rotate after the motors stop (inertia), together with gyro-based yaw error. The value applies to this prototype's mass, speed and floor surface, and would need recalibration if these change.

### 3.6 Stop routine and command handling

Setting PWM to 0 alone did not always stop the motors immediately under load. The stop routine:

1. Sets all PWM outputs to 0.
2. Pulls both BTS7960 enable lines LOW to fully de-energize the bridges.
3. Waits 100 ms.
4. Re-enables the drivers, so the chair stays ready for the next command.

**Command debounce:** in V8.1, noise on the serial line sometimes delivered the same character twice in one loop iteration. A doubled `f` started and immediately stopped the chair, which made it look unresponsive. V8.2 reduced the command set to `f/r/l`, filters out unknown bytes, and ignores a repeated character within 300 ms. The earlier version is kept in [`firmware/archive`](../firmware/archive/motor_control_v8_1/motor_control_v8_1.ino).

| Version | Commands | Changes |
|---|---|---|
| V8.1 | `b` start, `f` forward/stop, `r`, `l`, `s` emergency stop, `x` off | Drivers disabled until `b` |
| V8.2 | `f`, `r`, `l` | Drivers enabled at power-on, unknown-byte filter, 300 ms command debounce |

## 4. Speed limit history

The operational speed limit in software was first set to 0.30 m/s for indoor safety. After low-speed validation it was raised to 1.0 m/s, which is also the mechanical design limit. The prototype was tested with the firmware target of 2.0 km/h (≈ 0.556 m/s).
