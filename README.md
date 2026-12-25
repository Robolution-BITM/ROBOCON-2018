# Closed-Loop Tri-Holonomic Robot

Arduino firmware for a **three-wheel holonomic (tri-omni / kiwi drive)** omnidirectional mobile robot using **closed-loop velocity control**, **fixed-interval timer scheduling**, and **USB Host Shield 2.0** controller input.

Unlike differential-drive robots, a three-wheel holonomic platform can translate along any heading ($v_x, v_y$) while simultaneously rotating ($\omega$) in place. Closing the loop on each wheel with encoder feedback and PID control eliminates drift caused by motor mismatches, uneven payload distribution, floor friction, and battery voltage sag.

---

![ROBOCON-2018](ROBOCON-20018.png)

---

## Key Features

- **Full 3-DOF Planar Mobility:** Independent control of forward velocity ($v_x$), lateral strafing ($v_y$), and angular yaw rate ($\omega$).
- **Symmetric 120° Inverse Kinematics:** Maps body-frame velocity setpoints to individual wheel speeds with proportional saturation scaling to preserve heading direction.
- **Closed-Loop Per-Wheel PID Control:** Continuously regulates each motor's actual speed against its target speed using encoder feedback.
- **Deterministic Control Loop Timing:** Uses the bundled `Timer` library to run encoder sampling and PID updates at a fixed $\Delta t$, preventing timing jitter from USB polling or serial output.
- **USB HID Teleoperation:** Interfaces with external USB gamepads/controllers via `USB_Host_Shield_2.0`.

---

## System Architecture

```text
+-------------------+      SPI       +------------------------+
|  USB Controller / | -------------> |  USB Host Shield 2.0   |
|  HID Gamepad      |                |  (Axis & Button Parse) |
+-------------------+                +-----------+------------+
                                                 |
                                     Deadband & Scaling
                                                 v
                                    Body Velocity (vx, vy, w)
                                                 |
                                                 v
                                    +-------------------------+
                                    |   Inverse Kinematics    |
                                    |  & Saturation Scaling   |
                                    +------------+------------+
                                                 |
                                   Target Speeds (w1*, w2*, w3*)
                                                 |
    +--------------------------------------------+--------------------------------------------+
    |                                            |                                            |
    v                                            v                                            v
+---+------------------+                    +----+-----------------+                    +----+-----------------+
|   Wheel 1 PID Loop   |                    |   Wheel 2 PID Loop   |                    |   Wheel 3 PID Loop   |
|  (Timer fixed dt)    |                    |  (Timer fixed dt)    |                    |  (Timer fixed dt)    |
+---+------------------+                    +----+-----------------+                    +----+-----------------+
    | PWM + DIR                                  | PWM + DIR                                  | PWM + DIR
    v                                            v                                            v
+---+------------------+                    +----+-----------------+                    +----+-----------------+
| Motor Driver & M1    |                    | Motor Driver & M2    |                    | Motor Driver & M3    |
+---+------------------+                    +----+-----------------+                    +----+-----------------+
    | Quadrature Ticks                           | Quadrature Ticks                           | Quadrature Ticks
    +-----> Encoder 1 (w1)                       +-----> Encoder 2 (w2)                       +-----> Encoder 3 (w3)
```

---

## Drive Geometry & Kinematics

### Coordinate Frame & Wheel Layout

Using a right-handed robot body frame (**$+X$ forward**, **$+Y$ left**, **$+\omega$ counter-clockwise**), three omni wheels of radius $r$ are mounted symmetrically at $120^\circ$ intervals around a chassis circle of radius $R$:

```text
                       +X (Forward)
                           ^
                           |
                    [ Wheel 1 (0 deg) ]
                     <--- u1 (+Y)
                          / \
                         /   \
                        /  R  \
         +Y (Left) <---   (O)   (CCW +w)
                      /         \
                     /           \
       [ Wheel 2 ]                   [ Wheel 3 ]
        (120 deg)                     (240 deg)
```

- **Wheel mounting angles:** $\alpha_1 = 0^\circ$, $\alpha_2 = 120^\circ$, $\alpha_3 = 240^\circ$ *(if your physical chassis is rotated by an offset $\phi$, replace $\alpha_i$ with $\alpha_i + \phi$ in the equations below).*
- **Positive wheel direction:** Each wheel's positive tangential rolling direction points counter-clockwise around the chassis perimeter: $\hat{u}_i = (-\sin\alpha_i,\;\cos\alpha_i)$.

### Inverse Kinematics (Body Velocity $\rightarrow$ Wheel Speeds)

Given desired chassis linear velocities $(v_x, v_y)$ and angular velocity $\omega$, the required tangential velocity $v_i$ and angular velocity $\omega_i$ of wheel $i$ are:

$$v_i = -\sin(\alpha_i)\,v_x + \cos(\alpha_i)\,v_y + R\,\omega, \qquad \omega_i = \frac{v_i}{r}$$

In matrix form for $\alpha = (0^\circ,\;120^\circ,\;240^\circ)$:

$$\begin{bmatrix} v_1 \\ v_2 \\ v_3 \end{bmatrix} = \begin{bmatrix} 0 & 1 & R \\ -\frac{\sqrt{3}}{2} & -\frac{1}{2} & R \\ \frac{\sqrt{3}}{2} & -\frac{1}{2} & R \end{bmatrix} \begin{bmatrix} v_x \\ v_y \\ \omega \end{bmatrix}$$

Expanding per wheel:
- **Wheel 1 ($0^\circ$):** $v_1 = v_y + R\omega$
- **Wheel 2 ($120^\circ$):** $v_2 = -\frac{\sqrt{3}}{2}v_x - \frac{1}{2}v_y + R\omega$
- **Wheel 3 ($240^\circ$):** $v_3 = \frac{\sqrt{3}}{2}v_x - \frac{1}{2}v_y + R\omega$

### Saturation Scaling (Preserving Direction)

If combined translation and rotation pushes any wheel target above the motor's maximum achievable speed $v_{\max}$, clipping that single wheel independently causes the robot to veer off course. Instead, scale all three wheel targets uniformly:

$$s = \max\left(1,\;\frac{\max(\vert{}v_1\vert{},\vert{}v_2\vert{},\vert{}v_3\vert{})}{v_{\max}}\right), \qquad v_i' = \frac{v_i}{s}$$

### Forward Kinematics & Odometry (Wheel Speeds $\rightarrow$ Body Velocity)

From measured wheel tangential velocities $(v_1, v_2, v_3)$, actual body-frame velocities are recovered via the inverse matrix:

$$v_x = \frac{1}{\sqrt{3}}(v_3 - v_2), \qquad v_y = \frac{1}{3}(2v_1 - v_2 - v_3), \qquad \omega = \frac{1}{3R}(v_1 + v_2 + v_3)$$

Integrating these velocities over $\Delta t$ (rotated by current heading $\theta$) yields 2D dead-reckoning odometry $(x, y, \theta)$.

---

## Closed-Loop Control Pipeline

### 1. Fixed-Interval Scheduling (`Timer`)
Encoder speed estimation and PID integral/derivative terms depend directly on a consistent sample period $\Delta t$. The `Timer` library triggers the velocity sampling and control update on a fixed schedule (typically **10–50 ms** / **20–100 Hz**), isolating control stability from variable `loop()` execution times caused by USB polling or debug prints.

### 2. Encoder Velocity Estimation
Each motor's quadrature encoder triggers hardware/pin-change interrupts to increment or decrement a signed `volatile` tick counter $N_i$. At every timer tick:
1. Atomically read and reset $\Delta N_i$ (briefly disabling interrupts during the copy).
2. Convert ticks per interval to angular velocity or RPM:

$$\omega_i = \frac{2\pi\,\Delta N_i}{\text{CPR}_{\text{wheel}} \cdot \Delta t}, \qquad \text{RPM}_i = \frac{60\,\Delta N_i}{\text{CPR}_{\text{wheel}} \cdot \Delta t}$$

where $\text{CPR}_{\text{wheel}} = \text{PPR}_{\text{encoder}} \times \text{Gear Ratio} \times \text{Decoding Factor (1x/2x/4x)}$.

### 3. Per-Wheel Discrete PID Controller
For each wheel $i \in \{1, 2, 3\}$, error $e_i[k] = \omega_i^*[k] - \omega_i[k]$ drives the motor command $u_i[k]$:

$$u_i[k] = K_p\,e_i[k] + K_i \sum_{j=0}^{k} e_i[j]\,\Delta t + K_d\,\frac{e_i[k] - e_i[k-1]}{\Delta t}$$

Key practical safeguards for brushed DC omni drives:
- **Anti-windup:** Clamp the integral accumulator (or pause integration when PWM is saturated at $\pm 255$) to avoid overshoot after rapid reversals or wheel stalls.
- **Deadband compensation:** DC motors require a minimum PWM threshold to overcome static friction; apply a small feedforward offset for non-zero setpoints and command `0` PWM when target speed is inside a stop deadband.
- **Direction + magnitude split:** The sign of $u_i[k]$ sets the motor driver's `DIR` pin(s); $\min(\vert{}u_i[k]\vert{}, 255)$ drives the `PWM` pin.

### 4. USB Host Shield Teleoperation (`USB_Host_Shield_2.0`)
- Polls the USB Host Shield continuously via `Usb.Task()` in `loop()`.
- Applies a **joystick deadzone** (typically 5–10% around center) so analog stick drift does not creep the chassis.
- Maps left stick axes to $(v_x, v_y)$ and right stick X (or shoulder triggers) to $\omega$.
- **Failsafe:** If the controller disconnects or times out, immediately zero $(v_x, v_y, \omega)$ and reset PID integrators.
