# Rescue Robot

An autonomous search robot for disaster recovery. It patrols an area, steers
around obstacles, and when its sensors suggest a trapped person it stops,
sounds a locator buzzer and sends an SMS with its GPS position to a rescue
number.

**What it does not handle:** stairs, uneven ground or anything outside the forward
ultrasonic cone, and a victim who is still and silent, because every sensor it carries needs
movement, vibration or smoke to fire.

**This is firmware for physical hardware.** It compiles cleanly, but it has
not been run on a robot, and no field trial has been done. Everything below
about behaviour describes what the code does, not what has been observed.

## Build status

| Check | Result |
| --- | --- |
| Compiles for Arduino Uno (`arduino:avr:uno`) | Yes, with arduino-cli 1.6.1 and arduino:avr 1.8.8 |
| Flash used | 11,062 bytes (34% of 32,256) |
| RAM used | 737 bytes (35% of 2,048) |
| External libraries | None - GPS parsing and the SIM800 driver are in the sketch |
| Run on hardware | No |
| SMS delivered to a real phone | No - needs a SIM card and network |

## How it behaves

```
        ┌─────────────── patrol ───────────────┐
        │  forward until an obstacle is < 25cm │
        │  then: back up, turn right, continue │
        └──────────────┬───────────────────────┘
                       │ PIR motion, or vibration, or gas above threshold
                       │ sustained for about one second
                       ▼
        ┌────────────── alert ─────────────────┐
        │  stop, beep twice, send SMS with GPS │
        │  repeat the SMS every 60 s while the │
        │  evidence persists                   │
        └──────────────┬───────────────────────┘
                       │ about ten seconds with no evidence
                       ▼
                    back to patrol
```

Victim detection uses three cheap sensors because none of them is trustworthy
alone in a disaster scene: a PIR sensor sees a person moving, a vibration
switch hears tapping or scratching on rubble, and an MQ-2 gas sensor picks up
smoke. Any one of them raises the alert; the SMS says which one.

The loop is non-blocking (millis-based), so GPS sentences keep being parsed
while the robot drives. The only deliberate blocking is the obstacle-avoidance
manoeuvre and the AT-command exchange when an SMS is sent.

## Wiring

See [WIRING.md](WIRING.md) for the full pin table and power notes. In short:

| Part | Pins |
| --- | --- |
| HC-SR04 ultrasonic | trig D7, echo D8 |
| PIR HC-SR501 | D2 |
| SW-420 vibration switch | D3 (active low, internal pull-up) |
| MQ-2 gas sensor | A0 |
| NEO-6M GPS | TX to D4 (9600 baud) |
| SIM800L | TX to D6, RX to D10 (9600 baud) |
| L298N motor driver | D12, A1, A2, A3 |
| Buzzer | D9 |
| Status LED | D13 |

## Getting it running

1. Open `firmware/rescue_robot/rescue_robot.ino` in the Arduino IDE, or build
   from the command line:

   ```bash
   arduino-cli compile --fqbn arduino:avr:uno firmware/rescue_robot
   arduino-cli upload  --fqbn arduino:avr:uno -p /dev/ttyUSB0 firmware/rescue_robot
   ```

2. Set `ALERT_PHONE` at the top of the sketch to the rescue number, in
   international format. The placeholder is not a real number.
3. Fit a SIM card with SMS credit, and give the SIM800L its own 4 V supply
   that can deliver 2 A peaks - it will brown out on the Arduino's 5 V pin.
4. Open the serial monitor at 9600 baud to watch obstacle, alert and GPS
   messages.

## What it does not claim

* **No field test.** No victim has been found by this robot. Detection
  thresholds (gas 350, one second of evidence) are starting values, not tuned
  ones.
* **The SMS path is untested.** It uses the standard SIM800 text-mode
  commands (`AT+CMGF=1`, `AT+CMGS`, Ctrl+Z) and waits for the modem's replies,
  but it has never sent a message through a live network from here.
* **The GPS parser is minimal.** It reads GGA for position and RMC for fix
  validity. It does not handle every NMEA sentence, and it needs a clear view
  of the sky for a first fix.
* **Navigation is reactive, not planned.** It has no map, no SLAM and no
  return-to-base behaviour; it turns right when something is in the way.

## Layout

```
firmware/rescue_robot/rescue_robot.ino   the whole robot: sensors, motors, GPS, SMS
WIRING.md                                pin table, power and safety notes
```

## Licence

MIT, see `LICENSE`.
