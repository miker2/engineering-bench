# Engineering bench

Engineering code for robotics, computer vision, electronics and mechanical
projects: tools, experiments and test rigs.

Each project lives in its own top-level folder with its own README and tests.
Python projects are installable packages (`pyproject.toml`, `src/` layout), and
reusable pieces are imported between projects rather than copied.

## Projects

| Project | What it is |
| --- | --- |
| [camstream](camstream/README.md) | Watch, snapshot and record cameras from a browser or a script |
| [picam](picam/README.md) | Streams a Raspberry Pi camera module over the network for camstream |
| servobench | Camera-checked servo range and gear tests, built on camstream (below) |
| [gimbal](gimbal/README.md) | Point a two-servo pan/tilt camera gimbal at yaw/pitch angles, calibrated from its own camera |
| motor_tester | Arduino sketch for testing servos, DC motors and steppers (below) |

## Servo and motor test rig

An Arduino Duemilanove with an Adafruit Motor Shield drives the parts, and a
camera checks them.

| Path | What it is |
| --- | --- |
| `motor_tester/` | Arduino sketch: serial commands to drive the shield |
| `flash.sh` | Builds and uploads the sketch, then opens the serial monitor |
| `camstream/` | Python package: watch, snapshot and record cameras from a browser or script ([README](camstream/README.md)) |
| `servobench/` | Python package: camera-checked servo tests, built on camstream |
| `results/` | servobench output, not committed: JSON data, charts, shaft-location images |
| `servo_specs.md` | Published pulse specs for the servos being tested |

The sketch detects a V2 shield, and otherwise assumes a V1.

### Port access (once)

    sudo usermod -aG dialout $USER

Log out and back in for this to take effect. To use the port straight away,
until the Arduino is next unplugged:

    sudo setfacl -m u:$USER:rw /dev/ttyUSB0

### Run

    ./flash.sh

This builds, uploads and opens the monitor. Type a command, then Enter:

| Key | Test |
| --- | --- |
| `1` `2` | Sweep servo SER1 / SER2 |
| `n` | Hold the last servo at centre |
| `w` | Switch normal (1000-2000 us) / wide (600-2400 us) servo range |
| `a` `b` `c` `d` | Run DC motor M1 / M2 / M3 / M4 forward, then reverse |
| `x` `y` | Run stepper on M1+M2 / M3+M4, 200 steps each way |
| `p2 1500` | Hold servo 2 at 1500 µs (450-2550 µs allowed) |
| `0` | Stop everything |
| `?` | Show the commands |

Tests repeat until you stop them or start another.

### Power

- **Servos** run from the Arduino's 5 V. On USB, test one small servo at a time.
  If the Arduino resets when a servo moves, the servo is drawing too much
  current; that doesn't mean the servo is bad.
- **DC motors and steppers** need their own supply on the shield's power
  terminals. Remove the shield's power jumper first, so that supply stays
  separate from the Arduino. Check the polarity: reversing it can destroy
  the shield.
- Match the supply to the motor, within the shield's limits:

| Shield | Motor supply | Continuous current per channel |
| --- | --- | --- |
| V1 (L293D chips) | 4.5-25 V | 0.6 A |
| V2 (TB6612 chips) | 4.5-13.5 V | 1.2 A |

Switch the motor supply off before connecting or disconnecting a motor.

### Wiring

- **Servo:** brown or black wire to `-`, red to `+`, orange/yellow/white to `S`.
- **DC motor:** the two wires to either side of one M terminal. Polarity only
  changes which way it turns first.
- **Stepper:** one coil on M1, the other on M2 (or M3 and M4). Find the pairs
  with a multimeter: two wires of the same coil show a low resistance, and
  wires of different coils show none. On 5- and 6-wire motors, leave the
  centre taps unconnected.
- Work out a stepper's current as supply voltage / coil resistance. If that is
  over the shield's limit, use a lower voltage.

### Reading the results

| What you see | Likely meaning |
| --- | --- |
| Servo sweeps smoothly | Good |
| Servo turns round and round | Continuous-rotation servo, not a fault |
| Servo jitters or sticks at one spot | Worn potentiometer or stripped gear |
| Servo hums but doesn't move | Jammed, or stripped gears |
| Servo does nothing | Check the plug direction, then try a known-good servo |
| Stepper buzzes without turning | Coil wires paired wrongly, or too little power |
| DC motor only turns at high speed | Often normal; a stiff or worn motor is worse |

### Camera-checked range test

With camstream running and the camera seeing the servo:

    pip install -e ./camstream -e ./servobench     # once, from the repo root
    servobench range --servo 1 --marker pair --label disk
    servobench range --servo 2 --marker flag --color green --label hs311

Run it from the repo root. It finds the shaft by itself, steps out to each end stop, checks the gears
with slow sweeps, then sweeps smoothly limit to limit twice. Everything is
recorded as H.264 through camstream. Results go to `results/` (or `--results DIR`): the
`.json` data, a `.png` chart and a `_locate.jpg` showing where it found the
shaft.

Markers:

| Horn | Options |
| --- | --- |
| Single arm or flag | `--marker flag` |
| Two opposite marks, e.g. on a disk | `--marker pair` |
| Bar, cross or star | `--marker arms --arms 2` / `4` / `3` |

Add `--color green` for green horns. For white horns, `--white` sets the
brightness threshold: lower it (e.g. 110) on a dark background.

Useful options:
- `--park 2:1450` holds the other servo still during the test, e.g. turned
  so its horn can't hit the one being tested. Keep the horns' sweeps apart.
- `--confirm-us 200` probes further past an apparent end stop, for servos
  with a sluggish band.

#### servobench layout

In `servobench/src/servobench/`:

| Module | Responsibility |
| --- | --- |
| `arduino.py` | `MotorTester`: serial commands to the sketch, reset detection |
| `camera.py` | `Camera`: frames and recordings via `camstream.CamstreamClient` |
| `vision.py` | `MarkerSpec`, `AngleMeter`, `find_shaft`: image analysis only, no hardware |
| `range_test.py` | `RangeTest`: the procedure, given a driver, camera and marker spec |
| `analysis.py` | `summarise`: gear-health figures from the measurements |
| `report.py` | JSON and chart output |
| `cli.py` | `servobench` command line |

## Tests

No hardware needed:

    python -m unittest discover -s camstream/tests
    python -m unittest discover -s servobench/tests
