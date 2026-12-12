# Fire-Fighting Robot Car with Camera-Based Flame Detection

An autonomous robot car that searches for a flame with a camera, drives to it and sprays water
to put it out. A Raspberry Pi 4 finds the flame in the camera image, and an Arduino Uno drives the
robot, avoids obstacles and controls the water pump.

COM0454 Embedded Systems term project, İstanbul Kültür University, Fall 2026 (Group G2).

**Team:** Elif Naz Akdora, Barış Efe Türkmen, Bahattin Baran Serin, İrem Balkuv, Şafak Taner Beşkanat

![Demo sequence](docs/demo-sequence.jpg)

## How it works

1. **Search.** The robot stops and waits up to 5 s for the Raspberry Pi to report a flame.
   If none is reported, it pivots slightly to the right and looks again.
2. **Align.** The Pi sends the horizontal flame position `x` (−1 = far left, 0 = centre, +1 = far right).
   The Arduino turns the robot in short steps until the flame is centred (|x| ≤ 0.25).
3. **Approach.** The robot drives toward the flame. If the flame drifts (|x| > 0.40) it stops and aligns
   again; if the flame is lost it goes back to searching.
4. **Flame or obstacle.** When the HC-SR04 reads 30 cm or less twice in a row: if the flame is centred,
   the object is the flame and the robot continues to 20 cm. Otherwise it is an obstacle: the servo
   turns the sensor left and right, and the robot turns to the clearer side and searches again.
5. **Spray.** The robot stops and runs the pump until the flame has been gone for 1.5 s (at most 8 s
   per cycle). If the flame is still there, it aligns and sprays again.
6. **Flame sensor.** The flame sensor on D11 can stop the robot and start spraying at any stage.

![Control flowchart](docs/flowchart.png)

## Flame detection (Raspberry Pi)

`raspberry-pi/fire_detector.py` reads 640 × 480 images from a Camera Module 3 NoIR with a fixed
short exposure (2000 µs), so the room goes almost black and only very bright sources stay visible.
A bright spot is accepted as a flame only if it **flickers like a flame**: its size and shape change
quickly and irregularly, unlike a lamp, window or reflection. Large areas, thin streaks, lens ghosts
and surfaces that brighten together with the flame are rejected, and the camera movement of the
turning robot is compensated. An optional YOLO model (`best.pt`, not included) can support the
decision, but the flicker check is the main criterion.

The program also serves a live web page on port 8080 showing the camera image, the detected flame,
its direction and the status sent back by the Arduino.

![Web interface](docs/web-interface-flame.jpg)

## Hardware

| Part | Role |
|---|---|
| Arduino Uno | Motor control, sensors, pump, state machine |
| Raspberry Pi 4 + Camera Module 3 NoIR | Flame detection |
| L298N + 2 DC motors | Drive |
| HC-SR04 on SG90 servo | Distance to flame / obstacle scanning |
| Flame sensor module | Independent flame check |
| LR7843 MOSFET module + mini water pump | Spraying (flyback diode across the pump) |
| 2S Li-ion pack (7.4 V), 9 V battery, 5 V regulator | Power |

![Block diagram](docs/block-diagram.png)

### Arduino pins

| Pin | Connection |
|---|---|
| D5 / D6 (PWM) | L298N ENA / ENB (motor speed) |
| D4, D7 / D8, D12 | L298N IN1, IN2 / IN3, IN4 (direction) |
| D2 / D3 | HC-SR04 TRIG / ECHO |
| D9 | SG90 servo |
| D10 | LR7843 MOSFET (pump) |
| D11 | Flame sensor DO (LOW = flame) |

## Serial protocol

USB serial, 9600 baud, one line per message.

| Direction | Message | Meaning |
|---|---|---|
| Pi → Arduino | `A,<x>` | Flame seen at horizontal position x, e.g. `A,-0.35` |
| Pi → Arduino | `Y` | No flame |
| Arduino → Pi | `T,<state>,<distance cm>,<pump 0/1>` | Status line, once per second |

## Repository structure

```
arduino/ates_takip_v9/ates_takip_v9.ino   Arduino sketch running on the robot (state machine)
raspberry-pi/fire_detector.py             Flame detection, serial link and web interface
proteus/                                  Proteus simulation (project file, HEX, sketches)
  fire_robot/fire_robot.ino               Robot sketch used in the simulation
  pi_simulator/pi_simulator.ino           Second Arduino that sends the Pi's serial messages
docs/                                     Project report (PDF and DOCX) and figures
media/                                    Demo photos and video
```

## Running

**Arduino:** open `arduino/ates_takip_v9/ates_takip_v9.ino` in the Arduino IDE and upload it to the Uno.

**Raspberry Pi:**

```bash
sudo apt install python3-picamera2 python3-opencv python3-numpy python3-serial
python3 raspberry-pi/fire_detector.py --exposure 2000
```

The serial port is found automatically (`/dev/ttyACM*` or `/dev/ttyUSB*`). Open
`http://<pi-address>:8080` from a computer on the same network to see the live view.
Install `ultralytics` and put `best.pt` next to the script to enable the optional YOLO check.

**Simulation:** open `proteus/embedded_systems_term_project.pdsprj` in Proteus. Switches send
left, centre and right flame messages, and the HC-SR04 distance can be changed while it runs.

## Demo

Photos and a short video of the robot are in [`media/`](media/). The full report, with
connection tables, tests and results, is in [`docs/Fire_Fighting_Robot_Report.pdf`](docs/Fire_Fighting_Robot_Report.pdf).
