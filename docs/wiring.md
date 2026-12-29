# Wiring

## ESP32 pin map

| GPIO | Connected to |
|---|---|
| 21 / 22 | I²C SDA / SCL, 100 kHz (ToF ×3, MPU6050, TCS34725) |
| 13 | TB6612 PWMA (right motor) |
| 15 / 2 | TB6612 AIN1 / AIN2 |
| 14 | TB6612 PWMB (left motor) |
| 5 / 18 | TB6612 BIN1 / BIN2 |
| 4 | TB6612 STBY (10 kΩ pull-down) |
| 25 | MG996R lift signal |
| 26 | MG90S gripper signal |
| 23 / 19 / 27 | XSHUT: front / left / right ToF |
| 32 / 33 / 17 | 74HC4067 S0 / S1 / S2 |
| 36 (VP) | 74HC4067 SIG |
| 39 (VN) | Start button, 10 kΩ pull-up, active low |
| 12 | Status LED through 100 Ω |

The 74HC4067 S3 and EN pins are tied to GND.

## Power

```
2S LiPo (7.4 V)
 ├── XL4015 buck ── 5 V ──── servos
 └── MP1584 buck ── 3.3 V ── ESP32 3V3 pin and sensor modules
```

- The ESP32 5V pin is not connected.
- The SPDT switch isolates the ESP32 power from the rest while USB is plugged in.

## I²C addresses

| Device | Address |
|---|---|
| Front / left / right ToF | 0x30 / 0x31 / 0x32 (set at boot using XSHUT) |
| TCS34725 | 0x29 |
| MPU6050 | 0x68 or 0x69 (auto-detected) |
