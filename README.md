# Two-Wheels Self-Balancing Robot

A self-balancing robot built using Arduino Uno, MPU6050 gyroscope/accelerometer, L298N motor driver, and DC motors with encoders. The robot maintains balance using a PID (Proportional-Integral-Derivative) control algorithm.

## Table of Contents
- [Required Electronic Components](#required-electronic-components)
- [Circuit Connections](#circuit-connections)
- [Pin Configuration](#pin-configuration)
- [PID Algorithm Explained](#pid-algorithm-explained)
- [PID Tuning Guide](#pid-tuning-guide)
- [Software Setup](#software-setup)
- [Troubleshooting](#troubleshooting)

---

## Required Electronic Components

### Main Components

1. **Arduino Uno** (or compatible board)
   - Microcontroller for processing and control
   - Operating voltage: 5V

2. **MPU6050 Gyroscope + Accelerometer Module**
   - 6-axis motion tracking sensor
   - Measures tilt angle and rotation
   - I2C communication interface
   - Operating voltage: 3-5V

3. **L298N Motor Driver Module**
   - Dual H-bridge motor driver
   - Controls two DC motors independently
   - Input voltage: 7-12V (recommended 9-12V)
   - Output current: Up to 2A per channel
   - Built-in 5V regulator (optional)

4. **Two DC Geared Motors with Encoders**
   - Provides motion and speed feedback
   - Recommended voltage: 6-12V
   - Encoders for position/speed measurement
   - Gear ratio: 1:20 to 1:100 (depending on torque needs)

5. **Two Wheels**
   - Diameter: 65-100mm (affects stability)
   - Larger wheels = more stable but slower response

6. **Power Supply**
   - **For Motors**: 7.4V (2S LiPo) or 9-12V battery pack
   - **For Arduino**: USB or L298N 5V output (if load < 500mA)
   - Recommended: 2S LiPo (7.4V) or 3S LiPo (11.1V)

### Optional Components

7. **HM-10 Bluetooth Module** (for remote control)
   - BLE 4.0 module for wireless control
   - Operating voltage: 3.3V (requires voltage divider for RX)
   - Used with Dabble app for joystick control

8. **Voltage Regulator/Buck Converter** (recommended)
   - To provide stable 5V for Arduino if not using USB
   - Prevents power fluctuations from motors

### Additional Components
- **Jumper wires** (Male-to-Male, Male-to-Female)
- **Breadboard** (optional, for prototyping)
- **Battery holder** or LiPo connector
- **Switch** for main power on/off
- **Chassis/Frame** to mount all components

---

## Circuit Connections

### Overall System Diagram

```
                             POWER SUPPLY
                           ┌──────────────┐
                           │   Battery    │
                           │  (7-12V DC)  │
                           └───┬──────┬───┘
                               │      │
                              (+)    GND
                               │      │
                     ┌─────────┴──────┴─────────┐
                     │                           │
                ┌────▼──────────────────────┐    │
                │      L298N Motor Driver   │    │
                │                           │    │
                │  +12V   GND   5V(out)     │    │
                │    │     │      └──────────┼────┼──── Arduino 5V
                │    │     └───────────────── Arduino GND
                │                           │
                │  ENA ←── Arduino Pin 5    │
                │  IN1 ←── Arduino Pin 6    │
                │  IN2 ←── Arduino Pin 7    │
                │  IN3 ←── Arduino Pin 8    │
                │  IN4 ←── Arduino Pin 9    │
                │  ENB ←── Arduino Pin 10   │
                │                           │
                │  OUT1 ──┐  OUT3 ──┐       │
                │  OUT2 ──┤  OUT4 ──┤       │
                └─────────┼─────────┼───────┘
                          │         │
                    ┌─────▼──┐ ┌────▼───┐
                    │ Motor  │ │ Motor  │
                    │  Left  │ │ Right  │
                    └────────┘ └────────┘

                                      ┌────────────┐
                                      │  MPU6050   │
                                      │            │
                Arduino A4 (SDA) ────►│ SDA        │
                Arduino A5 (SCL) ────►│ SCL        │
                Arduino 5V       ────►│ VCC        │
                Arduino GND      ────►│ GND        │
                                      └────────────┘

                                      ┌────────────┐
                                      │  HM-10 BLE │
                                      │ (optional) │
                Arduino Pin 12   ────►│ TX         │
                Arduino Pin 13   ────►│ RX (÷ 3.3V)│
                Arduino 3.3V/5V  ────►│ VCC        │
                Arduino GND      ────►│ GND        │
                                      └────────────┘
```

### Power Wiring

```
Battery (+7-12V)  →  L298N +12V terminal
Battery GND       →  L298N GND terminal
L298N GND         →  Arduino GND (COMMON GROUND - CRITICAL!)
L298N 5V          →  Arduino 5V (if using L298N regulator, remove jumper)
```

> **⚠️ IMPORTANT**: Arduino GND and L298N GND MUST be connected together (common ground) for proper signal communication.

---

### MPU6050 to Arduino (I2C)

```
MPU6050 VCC  →  Arduino 5V
MPU6050 GND  →  Arduino GND
MPU6050 SDA  →  Arduino A4 (SDA)
MPU6050 SCL  →  Arduino A5 (SCL)
```

---

### L298N Motor Driver to Arduino

**Connection Table:**

| L298N Pin | Arduino Pin | Function                        |
|-----------|-------------|---------------------------------|
| ENA       | 5 (PWM)     | Speed control for Left Motor    |
| IN1       | 6           | Direction control 1 – Left Motor|
| IN2       | 7           | Direction control 2 – Left Motor|
| IN3       | 8           | Direction control 1 – Right Motor|
| IN4       | 9           | Direction control 2 – Right Motor|
| ENB       | 10 (PWM)    | Speed control for Right Motor   |

> **⚠️ Note**: Remove ENA and ENB jumpers on the L298N module to enable PWM speed control.

---

### Motors to L298N

```
Left Motor (+)   →  L298N OUT1
Left Motor (-)   →  L298N OUT2
Right Motor (+)  →  L298N OUT3
Right Motor (-)  →  L298N OUT4
```

**Motor Direction Control:**

```
Left Motor:
  IN1=HIGH, IN2=LOW  → Forward
  IN1=LOW,  IN2=HIGH → Backward
  IN1=LOW,  IN2=LOW  → Stop

Right Motor:
  IN3=HIGH, IN4=LOW  → Forward
  IN3=LOW,  IN4=HIGH → Backward
  IN3=LOW,  IN4=LOW  → Stop
```

---

### Encoders to Arduino

```
Left Encoder A   →  Arduino Pin 2 (INT0)
Left Encoder B   →  Arduino Pin 4
Left Encoder GND →  Arduino GND
Left Encoder VCC →  Arduino 5V

Right Encoder A  →  Arduino Pin 3 (INT1)
Right Encoder B  →  Arduino Pin 11
Right Encoder GND → Arduino GND
Right Encoder VCC → Arduino 5V
```

> **Note**: Channel A pins use hardware interrupts (INT0, INT1) for accurate pulse counting.

---

### HM-10 Bluetooth Module (Optional)

```
HM-10 VCC  →  Arduino 3.3V or 5V (check module specs)
HM-10 GND  →  Arduino GND
HM-10 TX   →  Arduino Pin 12 (RX) – direct connection
HM-10 RX   →  Arduino Pin 13 (TX) via voltage divider!
```

> **⚠️ CRITICAL**: HM-10 RX pin is 3.3V logic. MUST use a voltage divider:

```
Arduino Pin 13 (5V) → [1kΩ] → HM-10 RX
                               [2kΩ] → GND

Output Voltage = 5V × (2kΩ / (1kΩ + 2kΩ)) = 3.3V ✓
```

---

## Pin Configuration

### Complete Pin Summary

| Pin | Function                | Component          |
|-----|-------------------------|--------------------|
| 2   | Left Encoder A (INT0)   | Encoder            |
| 3   | Right Encoder A (INT1)  | Encoder            |
| 4   | Left Encoder B          | Encoder            |
| 5   | Motor A Speed (PWM)     | L298N ENA          |
| 6   | Motor A Dir 1           | L298N IN1          |
| 7   | Motor A Dir 2           | L298N IN2          |
| 8   | Motor B Dir 1           | L298N IN3          |
| 9   | Motor B Dir 2           | L298N IN4          |
| 10  | Motor B Speed (PWM)     | L298N ENB          |
| 11  | Right Encoder B         | Encoder            |
| 12  | Bluetooth RX            | HM-10 TX           |
| 13  | Bluetooth TX            | HM-10 RX (divider) |
| A4  | I2C Data (SDA)          | MPU6050            |
| A5  | I2C Clock (SCL)         | MPU6050            |

---

## PID Algorithm Explained

### What is PID?

PID (Proportional-Integral-Derivative) is a control algorithm that continuously calculates an error value and applies corrections to minimize it. For a balancing robot, it keeps the robot upright by adjusting motor speeds.

### The Three Components

#### 1. Proportional (P)

```
P = Kp × error
```

- **Error**: Difference between desired angle (0°) and current angle
- **Function**: Provides immediate correction proportional to the error
- **Effect**: Large error → Strong correction; Small error → Gentle correction
- **Too high**: Oscillations and overshooting
- **Too low**: Slow response, robot may fall

#### 2. Integral (I)

```
I = Ki × ∫(error × dt)
```

- **Function**: Accumulates error over time
- **Effect**: Eliminates steady-state errors and drift
- **Use case**: Corrects persistent lean due to weight imbalance
- **Too high**: Windup effect causing oscillations
- **Too low**: Robot slowly drifts or leans

Anti-windup — the code limits integral accumulation:
```cpp
integral = constrain(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
```

#### 3. Derivative (D)

```
D = Kd × (error - lastError) / dt
```

- **Function**: Predicts future error based on rate of change
- **Effect**: Dampens oscillations and overshooting
- **Too high**: Sensitive to noise, erratic behavior
- **Too low**: Overshooting and oscillations

### Complete PID Formula

```
output = (Kp × error) + (Ki × integral) + (Kd × derivative)
```

- **Positive output**: Motors spin forward (robot tilts backward)
- **Negative output**: Motors spin backward (robot tilts forward)
- **Zero output**: Motors stop (robot is balanced)

### PID Execution Flow

```
1.  Read angle from MPU6050
2.  Calculate error = setpoint - currentAngle
3.  Calculate P term = Kp × error
4.  Update integral += error × dt
5.  Calculate I term = Ki × integral
6.  Calculate derivative = (error - lastError) / dt
7.  Calculate D term = Kd × derivative
8.  Sum: output = P + I + D
9.  Apply output to motors
10. Store lastError for next cycle
```

---

## PID Tuning Guide

### Step-by-Step Tuning Process

#### Phase 1: Start with P-only Control

```cpp
Kp = 20.0;
Ki = 0.0;
Kd = 0.0;
```

- Hold robot upright and gently release, observe behavior
- **Falls immediately** → Increase Kp (try 30, 40, 50…)
- **Oscillates wildly** → Decrease Kp
- **Goal**: Find Kp where robot tries to balance but oscillates
- Typical range: **20–60**

#### Phase 2: Add D to Dampen Oscillations

```cpp
Kd = 0.5;
```

- **Still oscillating** → Increase Kd (try 1.0, 1.5, 2.0…)
- **Too sluggish** → Decrease Kd
- **Jittery/erratic** → Decrease Kd (noise sensitivity)
- Typical range: **0.5–3.0**

#### Phase 3: Add I to Eliminate Drift

```cpp
Ki = 0.1;
```

- **Robot drifts/leans** → Increase Ki slightly (0.2, 0.5, 1.0…)
- **Sudden oscillations** → Decrease Ki immediately
- **⚠️ WARNING**: Ki is very sensitive, use small increments
- Typical range: **0.1–5.0**

---

### Recommended Starting Configurations

#### Conservative (Stable, Slower Response)
```cpp
Kp = 20.0;
Ki = 0.3;
Kd = 0.8;
```
Good for: Heavy robots, beginners, initial testing.

#### Balanced (Good Stability, Moderate Response)
```cpp
Kp = 50.0;
Ki = 3.0;
Kd = 2.5;
```
Good for: Most robots, general use.

#### Aggressive (Fast Response)
```cpp
Kp = 70.0;
Ki = 5.0;
Kd = 3.0;
```
Good for: Light robots, quick recovery. May oscillate if not tuned well.

---

### PID Tuning Mode

Enable in code:
```cpp
constexpr bool PID_TUNING_MODE = true;
```

Send commands via Serial Monitor:
```
P50.5   → Set Kp = 50.5
I2.5    → Set Ki = 2.5
D1.8    → Set Kd = 1.8
S       → Show current values
R       → Reset integral
```

---

### Common Problems and Solutions

| Problem | Likely Cause | Solution |
|---------|-------------|----------|
| Robot falls immediately | Kp too low | Increase Kp by 10–20 |
| Robot oscillates rapidly | Kp too high or Kd too low | Decrease Kp or increase Kd |
| Robot drifts slowly | Ki too low | Increase Ki in small steps |
| Sudden wild oscillations | Ki too high (windup) | Decrease Ki, check integral limits |
| Jerky, erratic movements | Kd too high | Decrease Kd |
| Slow recovery from push | Kp or Kd too low | Increase Kp slightly |

---

### Safety Limits

```cpp
constexpr float FALL_ANGLE_THRESHOLD = 45.0;  // Stops motors if tilted > 45°
constexpr float INTEGRAL_LIMIT = 100.0;        // Prevents integral windup
constexpr int   MIN_PWM = 100;                 // Overcomes motor friction
```

### Tuning Trade-offs

| Parameter | Benefits | Risks |
|-----------|----------|-------|
| High Kp | Fast response, strong correction | Oscillations, amplifies noise |
| High Ki | Eliminates steady-state error | Integral windup, overshooting |
| High Kd | Dampens oscillations, smooth response | Noise-sensitive, sluggish |

### Tuning Process Summary

```
1. Start: Kp=20, Ki=0, Kd=0
2. Increase Kp until oscillations appear
3. Back off Kp by 20–30%
4. Add Kd to stop oscillations
5. Fine-tune Kp and Kd together
6. Add small Ki to eliminate drift
7. Test thoroughly with disturbances
8. Adjust as needed for your specific robot
```

---

## Software Setup

### 1. Install PlatformIO
- Install PlatformIO IDE extension in VS Code, or use PlatformIO Core CLI.

### 2. Install Dependencies
Libraries are auto-installed from `platformio.ini`:
- **MPU6050_tockn**: MPU6050 sensor library
- **Wire**: I2C communication
- **Dabble**: Bluetooth control (optional)

### 3. Upload Code
```bash
pio run --target upload
```

### 4. Serial Monitor
```bash
pio device monitor -b 115200
```

### 5. Test Modes
```cpp
constexpr bool TEST_MODE       = true;  // Motor test mode
constexpr bool TEST_MPU6050    = true;  // Sensor test mode
constexpr bool PID_TUNING_MODE = true;  // PID tuning mode
constexpr bool VERBOSE_LOGGING = true;  // Debug logs
```

---

## Troubleshooting

### Robot Falls Immediately
- Check MPU6050 orientation (AngleX should be pitch axis)
- Increase Kp gain
- Verify motor directions (use motor test mode)
- Check battery voltage (needs adequate power)

### Motors Don't Move
- L298N power supply connected? (7–12V)
- Common GND between Arduino and L298N?
- ENA/ENB jumpers removed on L298N?
- Motor wires properly connected to OUT1–OUT4?

### Robot Oscillates Wildly
- Decrease Kp gain
- Increase Kd gain
- Check Ki for windup (reduce if too high)
- Verify MPU6050 is mounted securely (no vibrations)

### Both Motors Move When Testing One
- Check wiring: OUT1/OUT2 → Left, OUT3/OUT4 → Right
- Verify ENA controls left motor, ENB controls right motor
- Motors might be wired in parallel (fix wiring)

### Robot Drifts Slowly
- Increase Ki gain slightly
- Check for weight imbalance (center of mass)
- Recalibrate MPU6050 (keep robot still during calibration)

### Encoder Counts Not Working
- Check encoder power (5V and GND)
- Verify Channel A connected to pins 2 and 3 (interrupts)
- Test encoder output with multimeter or oscilloscope

### Bluetooth Not Connecting
- HM-10 powered correctly? (3.3V or 5V depending on module)
- Voltage divider on RX pin (Arduino 5V → HM-10 3.3V)
- Dabble app installed and BLE enabled on phone?
- HM-10 baud rate set to 9600

---

## Tips for Success

1. **Start simple**: Get motors working first, then add PID
2. **Test incrementally**: One component at a time
3. **Use serial monitor**: Essential for debugging
4. **Document your values**: Keep notes of working PID values
5. **Balance weight**: Keep center of mass low and centered
6. **Wheel size matters**: Larger wheels = more stability
7. **Surface matters**: Test on smooth, flat surface first

## Safety Notes

- Always test in a safe area away from obstacles
- Start with conservative PID values
- Monitor battery voltage (low voltage = weak performance)
- Use appropriate power supply (underpowered = poor performance)
- Secure all connections to prevent shorts
- Keep fingers away from wheels during testing

---

## License

MIT License

Copyright (c) 2026 miendq1

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

## Contributing

Contributions are welcome! Please test thoroughly before submitting pull requests.

---

**Happy Balancing!**
