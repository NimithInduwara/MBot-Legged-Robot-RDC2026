# Hardware

## Components

| Part | Qty | Role |
|---|---|---|
| ESP32 WROOM-32D DevKit (38-pin) | 1 | Main controller |
| TB6612FNG | 1 | Motor driver |
| JGY370 worm gear motor, 40 RPM (no encoder) | 2 | Leg drive |
| 2S LiPo, 7.4 V 2200 mAh 60C | 1 | Power |
| XL4015 buck (5 V) | 1 | Servo supply |
| MP1584 buck (3.3 V) | 1 | Logic and sensor supply |
| TCRT5000 8-channel analog IR array | 1 | Line sensing |
| 74HC4067 multiplexer | 1 | Reads the IR array |
| MPU6050 (GY-521) | 1 | Heading |
| VL53L0X ToF sensor | 3 | Front, left and right distance |
| TCS34725 | 1 | Ball colour |
| MG996R servo | 1 | Arm lift |
| MG90S servo | 1 | Gripper |

Also: start button, status LED, main switch and an SPDT switch that isolates the ESP32 on USB.

## Dimensions

| Measurement | Value |
|---|---|
| Maximum length | 18.7 cm |
| Maximum width | 18.0 cm |
| Motor shaft to IR array | 5 cm |
| Motor shaft to front of robot | 10 cm |
| IR array width | 10 cm |
| Side ToF face to side of robot | 1.2 cm |
| Front ToF to ball when grabbing | 7 cm |

## Performance notes

- Motors do not turn below PWM 150 (of 255).
- Walking speed is about 17 mm/s at PWM 160.
