# Payload Reloader System (PRS) — ESP32-C3 Firmware

ESP32-C3 firmware for the **Payload Reloader System (PRS)**, which drives 18 motors organized into 3 sections, controlled via SUMD telemetry received from the receiver/flight controller. The system uses 2 SUMD channels: one channel selects and fires a section's reload sequence through a relay, and the second channel positions a servo used for an auxiliary mechanical function.

---

## 1. SUMD Reception

The firmware reads SUMD frames over UART1 (TX on GPIO8, RX on GPIO7, 115200 baud) inside `sumd_task`, which runs at the highest priority (10) to ensure frames are parsed promptly.

A byte-level state machine looks for the vendor header (`0xA8`), followed by a status byte (`0x01` or `0x81`), a channel count byte, and then that many 16-bit channel values (high byte first). While iterating through channels, it specifically extracts:

| Channel | Stored in | Used for |
|---|---|---|
| **8** (`TARGET_CHANNEL`) | `target_value_A` | Relay / section control |
| **6** (`SECOND_CHANNEL`) | `target_value_B` | Servo control |

---

## 2. Relay / Section Control (`target_value_A`)

`control_task` (priority 5, 10 ms loop) evaluates `target_value_A` against fixed ranges to decide which of the 3 relays — and therefore which motor section of the PRS — is activated:

| `target_value_A` range | Relay | Section | `seq` |
|---|---|---|---|
| 9500–11000 | RELAY1 ON | Section A | 1 |
| 11000–13000 | RELAY2 ON | Section B | 2 |
| 14000–17000 | RELAY3 ON | Section C | 3 |
| < 9000 | All relays OFF | Idle/reset | 0 |

**Behavior notes:**
- Each relay is **edge-triggered**: it only switches ON once when the value first enters its range (guarded by `stateR1/2/3` flags), so holding the channel in that range doesn't repeatedly re-trigger it.
- Once a relay turns ON, a **10-second auto-off timer** starts for that specific relay (tracked independently per relay via `stopA/B/C_timer` and `stopA/B/C_pending`), after which it automatically switches back OFF. This timer logic is non-blocking, so it doesn't stall the relay-evaluation loop or the servo logic running in the same task.
- Relays are wired **active-LOW** in this code (`gpio_set_level(...,1)` turns them ON, `0` turns them OFF) on GPIO10, GPIO2, and GPIO3 respectively.

---

## 3. Servo Control (`target_value_B`)

The same `control_task` loop also continuously sets a single servo (on GPIO9, 50 Hz, 14-bit LEDC resolution) to one of three fixed pulse-width positions based on `target_value_B`:

| `target_value_B` range | Position | Pulse width |
|---|---|---|
| < 9000 | `SERVO_POSA` | 650 µs |
| 11000–13000 | `SERVO_POSB` | 450 µs |
| > 15000 | `SERVO_POSC` | 850 µs |

Unlike the relay logic, this servo positioning has **no edge-detection or timer** — it's re-applied every loop iteration as long as the value stays within a defined range. There's a gap between 9000–11000 and 13000–15000 where no position is explicitly set (the servo simply holds its last commanded position).

---

## 4. LED Status Indicator (`led_task`, 9 LEDs on GPIO21)

On boot, `led_task` (priority 4) runs a long, purely cosmetic startup animation sequence in this order:

1. Blue power-on glow
2. Left-to-right scanner
3. Right-to-left scanner
4. Green 3-LED loading bar across 3 groups
5. Purple "pulse" breathing effect (2 cycles)
6. Rotating red/green/blue dots (9 steps)
7. Fast red knight-rider sweep (3 cycles)
8. Full white flash ("system ready")
9. Fade to black

After the animation completes, it enters an infinite status loop that reflects the current active section (`seq`) using 3 LED zones (LEDs 0–2, 3–5, 6–8 corresponding to the 3 relay sections):

- The zone matching the active `seq` lights **solid blue** if `target_value_B` is below 9000, or **blinks** blue (750 ms on/off) if `target_value_B` is at or above 9000.
- The other zones are turned off.
- If `seq == 0` (idle), the middle zone (3–5) is used as the indicator zone shown/blinked per the same `target_value_B` condition, while the side zones (0–2, 6–8) stay off.
- If `seq` is anything other than 0/1/2 (i.e. 3), all LEDs are turned off.

---

## 5. Task Structure

| Task | Priority | Role |
|---|---|---|
| `sumd_task` | 10 | Parses incoming SUMD frames, extracts channel 8 and channel 6 values |
| `control_task` | 5 | Drives the 3 section relays (with 10s auto-off) and the servo position |
| `led_task` (`indicator`) | 4 | Plays boot animation, then shows ongoing section/status indication |

---

## 6. Note on the 18-Motor / 3-Section Structure

The code itself only directly drives **3 relays and 1 servo**; it does not address 18 individual motors. Based on the described hardware, each relay is understood to be the enable/trigger signal for one section's group of motors (18 motors ÷ 3 sections = 6 motors per section) in the physical PRS hardware, rather than something visible directly in this firmware's logic.