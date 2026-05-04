# 4WD Land Rover — Step-by-Step Assembly Guide

> Follow these steps **in order**. Each step builds on the previous one.
> ⚡ = Power off before this step | 🔌 = Can do with power on

---

## Phase 1: Power System (do this FIRST, everything unplugged)

> [!NOTE]
> **Solar panel not available yet?** No problem. The steps below use the 18650 battery as the sole power source. Pre-charge it before starting. When your solar panel arrives, see "Adding the Solar Panel Later" at the bottom of this guide.

### Step 1 ⚡ — Pre-Charge Your 18650 Battery
- **Charge the 18650 battery fully** using one of these methods:
  - 🔌 **USB charger**: Plug a micro-USB cable into the TP4056 module's USB port (no solar panel needed — the USB port charges the battery directly)
  - 🔋 **External 18650 charger**: If you have a standalone li-ion charger, charge the battery in that and then insert it into the holder
- Wait for the TP4056 **blue LED** (full charge). Red LED = still charging.

### Step 2 ⚡ — TP4056 → 18650 Battery
- Connect TP4056 **B+** → 18650 battery holder **positive (+)**
- Connect TP4056 **B−** → 18650 battery holder **negative (−)**
- **Insert the charged 18650 battery** into the holder (check polarity!)

> [!TIP]
> Leave the TP4056 wired in permanently. You can recharge anytime by plugging a micro-USB cable into its USB port — no need to remove the battery.

### Step 3 ⚡ — Battery → MT3608 Boost Converter
- Connect battery holder **positive (+)** → MT3608 **VIN+**
- Connect battery holder **negative (−)** → MT3608 **VIN−**
- **Before connecting anything to MT3608 output**, use a multimeter and turn the MT3608 potentiometer until output reads exactly **5.0V**

### Step 4 ⚡ — MT3608 → Arduino Uno
- Connect MT3608 **VOUT+** → Arduino **5V pin**
- Connect MT3608 **VOUT−** → Arduino **GND pin**

> [!CAUTION]
> Connect MT3608 to the **5V pin**, NOT the VIN pin. VIN goes through the onboard regulator and would drop voltage.

### Step 5 ⚡ — Battery → L298N Motor Driver
- Connect battery holder **positive (+)** → L298N **12V input terminal**
- Connect battery holder **negative (−)** → L298N **GND terminal**
- Remove the **5V jumper** on the L298N (since you're not using its built-in regulator)

> ✅ **Checkpoint**: You now have power for both logic (5V) and motors (battery voltage). Do NOT power on yet.

---

## Phase 2: Motor Wiring

### Step 6 ⚡ — Wire Motors in Parallel Pairs

**Left side pair:**
- Front Left motor **+** wire → twist together with Rear Left motor **+** wire
- Front Left motor **−** wire → twist together with Rear Left motor **−** wire

**Right side pair:**
- Front Right motor **+** wire → twist together with Rear Right motor **+** wire
- Front Right motor **−** wire → twist together with Rear Right motor **−** wire

### Step 7 ⚡ — Connect Motor Pairs → L298N Outputs

| Motor Pair | L298N Terminal |
|-----------|----------------|
| Left pair wire 1 | **OUT1** |
| Left pair wire 2 | **OUT3** |
| Right pair wire 1 | **OUT2** |
| Right pair wire 2 | **OUT4** |

> Tighten the screw terminals firmly. Loose connections cause intermittent issues.

> [!TIP]
> Don't worry about +/− polarity yet. If a motor spins the wrong direction during testing, just swap its two wires at the L298N terminal.

---

## Phase 3: Arduino → L298N Control Wires

### Step 8 ⚡ — Speed Control (PWM) Wires

| Arduino Pin | → | L298N Pin | Purpose |
|-------------|---|-----------|---------|
| **D3** | → | **ENA** | Left pair speed |
| **D5** | → | **ENB** | Right pair speed |

### Step 9 ⚡ — Direction Control Wires

| Arduino Pin | → | L298N Pin | Purpose |
|-------------|---|-----------|---------|
| **D6** | → | **IN1** | Left pair direction A |
| **D7** | → | **IN2** | Left pair direction B |
| **D8** | → | **IN3** | Right pair direction A |
| **D9** | → | **IN4** | Right pair direction B |

### Step 10 ⚡ — Common Ground
- Connect L298N **GND** → Arduino **GND** (if not already sharing ground through battery)

> ✅ **Checkpoint**: Motors and driver are fully wired. Still don't power on.

---

## Phase 4: ESP32-CAM Connection

### Step 11 ⚡ — Power the ESP32-CAM from Arduino
- Connect Arduino **5V pin** → ESP32-CAM **5V/VCC pin**
- Connect Arduino **GND** → ESP32-CAM **GND pin**

### Step 12 ⚡ — UART Communication (Arduino ↔ ESP32-CAM)

| Arduino Pin | → | ESP32-CAM Pin | Direction |
|-------------|---|---------------|-----------|
| **D11** (SoftSerial TX) | → | **GPIO 12** | Arduino sends commands to ESP32 |
| **D10** (SoftSerial RX) | ← | **GPIO 13** | ESP32 sends to Arduino |

### Step 13 ⚡ — Add Pull-Down Resistor on GPIO 12
- Solder/connect a **10kΩ resistor** between ESP32-CAM **GPIO 12** and **GND**
- This prevents boot failure (GPIO 12 controls flash voltage at startup)

> [!WARNING]
> **Do NOT skip this resistor.** Without it, the ESP32 may randomly fail to boot when the Arduino is already powered (its TX line can hold GPIO 12 HIGH).

> ✅ **Checkpoint**: All logic wiring complete.

---

## Phase 5: Buzzer

### Step 14 ⚡ — Connect Buzzer
- Connect buzzer **positive (+)** leg → Arduino **D2**
- Connect buzzer **negative (−)** leg → Arduino **GND**

> ✅ **Checkpoint**: All hardware wiring is complete!

---

## Phase 6: Upload Code (NOW you can power on)

### Step 15 🔌 — Upload Arduino Code FIRST
1. Connect Arduino to PC via USB
2. Open `rover_arduino/rover_arduino.ino` in Arduino IDE
3. Select **Board: Arduino Uno**, correct **Port**
4. Click **Upload**
5. Open Serial Monitor (9600 baud) → should see: `4WD Land Rover — Arduino Ready`
6. You should hear **two short beeps** from the buzzer

### Step 16 🔌 — Upload ESP32-CAM Code
1. **Edit WiFi credentials** in `rover_esp32cam.ino` (lines 8–9):
   ```cpp
   const char* ssid     = "YOUR_ACTUAL_WIFI_NAME";
   const char* password = "YOUR_ACTUAL_PASSWORD";
   ```
2. Connect ESP32-CAM to PC via FTDI adapter (GPIO 0 → GND for flash mode)
3. Open `rover_esp32cam/rover_esp32cam.ino` in Arduino IDE
4. Select **Board: AI Thinker ESP32-CAM**
5. Click **Upload**
6. **Remove GPIO 0 → GND jumper** after upload
7. Press **RST button** on ESP32-CAM
8. Open Serial Monitor (115200 baud) → should see:
   ```
   Camera initialized OK
   Connected! IP: 192.168.x.x
   Dashboard: http://rover.local
   Stream: http://192.168.x.x:81/stream
   ```

---

## Phase 7: Test Everything

### Step 17 🔌 — Dashboard Test
1. Open a browser on your phone/laptop (same WiFi network)
2. Go to **`http://rover.local`** (or the IP address from Serial Monitor)
3. You should see the FPV camera feed + control buttons

### Step 18 🔌 — Motor Direction Test
1. **Lift the rover off the ground** (wheels in air)
2. Press **Forward** → all 4 wheels should spin forward
3. Press **Backward** → all 4 wheels should spin backward
4. Press **Left** → left wheels reverse, right wheels forward
5. Press **Right** → right wheels reverse, left wheels forward
6. If any pair spins the wrong way → **swap its 2 wires at the L298N terminal**

### Step 19 🔌 — Safety Test
1. Press Forward, then **close the browser tab**
2. Rover should **auto-stop within 500ms** (watchdog)
3. Test the **horn button** and **H key**
4. Test the **speed slider** (wheels should spin slower/faster)

### Step 20 🔌 — Road Test
1. Place rover on the ground
2. Drive it around — test all directions
3. Check that the camera stream stays smooth while driving

---

## Quick Troubleshooting

| Problem | Fix |
|---------|-----|
| ESP32 won't boot / keeps restarting | Check 10kΩ pull-down on GPIO 12 |
| No WiFi connection | Verify SSID/password, check Serial Monitor |
| Motors don't move | Check ENA/ENB jumpers removed and wired to D3/D5 |
| Motors spin wrong direction | Swap the 2 wires for that motor pair at L298N |
| Camera shows black | Check ESP32-CAM ribbon cable is seated properly |
| Dashboard loads but no stream | Check that port 81 isn't blocked by your router |
| Rover doesn't stop | Check D10/D11 ↔ GPIO12/13 UART wires |

---

## 🔋 Adding the Solar Panel Later

> When your solar panel arrives, add it in **under 2 minutes** — no other wiring changes needed.

### What to do:
1. **Power off** the rover
2. Connect solar panel **positive (+)** wire → TP4056 **IN+**
3. Connect solar panel **negative (−)** wire → TP4056 **IN−**
4. That's it — the TP4056 will now charge from **both** solar and USB (solar takes priority when available)

> [!TIP]
> The solar panel acts as a trickle charger. It keeps the 18650 topped up during outdoor use, extending your run time significantly. The rover works fine without it — you just need to USB-charge more often.
