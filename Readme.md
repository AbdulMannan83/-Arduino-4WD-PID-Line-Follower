# Arduino 4WD PID Line Follower

A four-wheel robot follows black tape using an Arduino Uno, five digital infrared sensors and one L298N motor driver. The robot learns which sensor reading means black and briefly turns to determine the steering direction. The sketch combines PID steering on curves with separate routines for sharp corners and lost lines.

**[Open the Arduino sketch](SelfSettingPID/SelfSettingPID.ino)**

## Hardware and connections

The L298N drives two TT motors in parallel on each side. Channel A drives the left wheels and channel B drives the right wheels.

| Connection | Arduino Uno | Purpose |
| --- | --- | --- |
| L298N IN1, IN2 | D2, D3 | Channel A direction |
| L298N IN3, IN4 | D4, D5 | Channel B direction |
| L298N ENA | D9 | Channel A PWM |
| L298N ENB | D10 | Channel B PWM |
| IR strip OUT1 through OUT5 | A0 through A4 in order | Digital line readings |
| Driver and sensor ground | GND | Common reference |

Remove the ENA and ENB jumpers for PWM control. Verify the motor supply voltage and the combined current of each motor pair against the hardware ratings.

## Run the robot

1. Open `SelfSettingPID/SelfSettingPID.ino` in Arduino IDE. Select Arduino Uno and the connected port. The sketch uses only the Arduino core.
2. Upload the sketch with motor power off. Place the robot on the track with the centre sensor over the tape and the two outer sensors over the floor.
3. Allow space for the automatic steering test. Enable motor power and press RESET. The robot begins following the line after calibration.
4. For diagnostics, use the Serial Monitor at **115200 baud**. On a white floor with black tape under A2, the tested sensor strip reads `11011` in A0 to A4 order.

## Control and tuning

The controller averages the weights of the sensors over the tape. The weights run from −4 at A0 to +4 at A4. The steering test establishes the sign of the correction. On a curve, one motor channel speeds up as the other slows down. The controller clears its PID history during pivots and line recovery.

| Setting | Starting value | Effect |
| --- | --- | --- |
| `USE_PID` | `true` | Set to `false` to compare the original straight-or-spin steering |
| `KP`, `KI`, `KD` | 32, 2, 0.18 | Proportional, integral and derivative gains |
| `SPEED` | 180 | Straight-line PWM command before trim |
| `TRIM_A`, `TRIM_B` | −8, 0 | Individual channel adjustments |
| `PID_MS` | 5 ms | Target interval during PID steering |
| `CORNER_MS` | 60 ms | Additional forward travel time before a corner pivot |

On a steady centred line the two commands are 180 and 180. Motor trim changes the actual PWM to 172 on D9 and 180 on D10. Compare runs on the same track and change one parameter at a time.

## Test status

The original steering routine was tested on the robot. The PID version has passed simulated control tests. Its gains still need validation on the physical track. The sketch handles local turns and line recovery without storing a maze map.
