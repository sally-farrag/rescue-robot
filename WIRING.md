# Wiring

Target board: Arduino Uno (or Nano with the same pin numbers).

## Pin table

| Function | Arduino pin | Connects to | Notes |
| --- | --- | --- | --- |
| Ultrasonic trigger | D7 | HC-SR04 `Trig` | |
| Ultrasonic echo | D8 | HC-SR04 `Echo` | 5 V tolerant output; if you use a 3.3 V board add a divider |
| PIR output | D2 | HC-SR501 `OUT` | 3.3 V output works as a HIGH on the Uno |
| Vibration switch | D3 | SW-420 `DO` | Active LOW, `INPUT_PULLUP` enabled |
| Gas sensor | A0 | MQ-2 `AO` | Needs 24-48 h burn-in and a warm-up of a few minutes |
| GPS receive | D4 | NEO-6M `TX` | 9600 baud; only the GPS transmit line is used |
| GSM receive | D6 | SIM800L `TXD` | 9600 baud |
| GSM transmit | D10 | SIM800L `RXD` | Through a divider: SIM800 RX is 2.8 V logic |
| Motor left forward | D12 | L298N `IN1` | |
| Motor left back | A1 | L298N `IN2` | Used as a digital pin |
| Motor right forward | A2 | L298N `IN3` | |
| Motor right back | A3 | L298N `IN4` | |
| Buzzer | D9 | passive buzzer `+` | Driven with `tone()` |
| Status LED | D13 | built-in LED | Lit while alerting |

Both SoftwareSerial ports are created with the receive pin first:
`gpsSerial(4, 5)` and `gsmSerial(6, 10)`. Pin 5 is reserved and unused, so a
four-wire GPS connector can be plugged in without rewiring.

## Power

Three separate supplies, common ground:

| Rail | Feeds | Requirement |
| --- | --- | --- |
| 5 V (Arduino) | sensors, GPS | USB or a 5 V regulator |
| 4 V, 2 A | SIM800L | separate buck converter; the modem draws current spikes that reset the board on a shared 5 V rail |
| 7-12 V | L298N motor supply | battery pack; the L298N has its own 5 V regulator for the motors' logic |

Tie all grounds together, including the motor driver's. A missing common
ground is the most common reason the GPS never gets a fix or the modem never
registers.

## Motor driver

The L298N's `ENA` and `ENB` jumpers stay fitted: the sketch drives the motors
at full speed and only changes direction, so no PWM pins are needed.

## Safety

The robot drives on its own. Test it with the wheels off the ground first, and
keep a hand on the power switch: with the motors at full speed and no
proximity cutoff on the sides, it will happily drive into a wall it did not
see.
