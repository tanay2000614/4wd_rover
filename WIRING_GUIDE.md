# 4WD Land Rover — Wiring Guide

## ⚡ What Changed (vs. original code)

Only **2 wires** need to move — the UART connection between Arduino and ESP32-CAM.

### OLD wiring (broken — conflicts with USB serial):
```
Arduino D11 (TX) ──→ ESP32 GPIO 3 (RX)   ❌ REMOVE
Arduino D10 (RX) ←── ESP32 GPIO 1 (TX)   ❌ REMOVE
```

### NEW wiring (correct):
```
Arduino D11 (TX) ──→ ESP32 GPIO 12 (RX)  ✅
Arduino D10 (RX) ←── ESP32 GPIO 13 (TX)  ✅
```

---

## Full Wiring Reference

### Arduino Uno → L298N Motor Driver
| Arduino Pin | L298N Pin | Purpose          |
|-------------|-----------|------------------|
| D3          | ENA       | Left motor speed (PWM) |
| D5          | ENB       | Right motor speed (PWM) |
| D6          | IN1       | Left motor dir A |
| D7          | IN2       | Left motor dir B |
| D8          | IN3       | Right motor dir A |
| D9          | IN4       | Right motor dir B |

### L298N → Motors (parallel pairs)
| L298N Output | Motor(s)                 |
|--------------|--------------------------|
| OUT1         | Front Left + Rear Left   |
| OUT3         | Front Left + Rear Left   |
| OUT2         | Front Right + Rear Right |
| OUT4         | Front Right + Rear Right |

### Arduino ↔ ESP32-CAM (UART)
| Arduino Pin       | ESP32-CAM Pin | Direction |
|-------------------|---------------|-----------|
| D11 (SoftSerial TX) | **GPIO 12**   | Arduino → ESP32 |
| D10 (SoftSerial RX) | **GPIO 13**   | ESP32 → Arduino |

### Buzzer
| Arduino Pin | Component |
|-------------|-----------|
| D2          | Buzzer +  |

### Power
| Source        | → Destination     | Notes                          |
|---------------|-------------------|--------------------------------|
| Solar Panel   | → TP4056 IN+/IN-  | 7.5V / 1.3W                   |
| TP4056 B+/B-  | → 18650 Battery   | 3.7V 2200mAh charging         |
| Battery       | → MT3608 IN       | Boost 3.7V → 5V               |
| MT3608 OUT    | → Arduino 5V + GND| Powers Arduino                 |
| Arduino 5V    | → ESP32-CAM VCC   | Filtered power for WiFi stability |
| Battery       | → L298N 12V IN    | Direct power for motors        |
| Arduino GND   | → ESP32 GND       | Common ground (essential!)     |
| L298N GND     | → Battery GND     | Common ground                  |
