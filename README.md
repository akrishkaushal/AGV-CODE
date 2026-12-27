# Differential-drive AGV

Arduino firmware for a two-wheel mobile robot. The main sketch converts forward speed and yaw rate into wheel targets, runs a PID controller on each wheel and estimates position from encoder ticks.

![Simulated left turn at 0.30 m/s and 0.50 rad/s. Left and right wheel targets are 0.24 and 0.36 m/s.](docs/left-turn.svg)

## Try the demo

Download [index.html](demo/index.html) using **Download raw file**, then open it in a browser. Pick a turn, move the time slider or export a four-second run as CSV. The simulation assumes perfect wheel tracking. It uses no hardware or measured data.

## Choose one sketch

Open the corresponding `.ino` file in the Arduino IDE, select the board you use and click **Verify**. Each folder is a separate sketch.

| Sketch | Input | Serial output | Nominal interval |
| --- | --- | --- | --- |
| [Velocity control](firmware/velocity_control/velocity_control.ino) | Forward speed and yaw rate | x, y, heading, left speed, right speed | 200 ms |
| [PID tuning](firmware/pid_tuning/pid_tuning.ino) | Fixed 1.0 m/s target on both wheels | Left target and measured speed | 200 ms |
| [Encoder stream](firmware/encoder_stream/encoder_stream.ino) | Signed left and right PWM, −255 to 255 | Cumulative left and right counts | 50 ms |

> [!WARNING]
> The tuning sketch commands motion on startup. The other two sketches retain the last command if serial communication stops. Keep motor power disconnected during setup. There is no command timeout or automatic emergency stop.

## How velocity control works

![The host sends velocity commands. Two PID loops drive the wheels. Encoders feed measured speed back to the loops and odometry returns pose to the host.](docs/control-loop.svg)

At **115200 baud**, send one comma-separated pair per line. For example, `0.30,0.50` requests 0.30 m/s forward and 0.50 rad/s to the left. With the configured 0.24 m wheel spacing, each wheel differs from the centre speed by 0.50 × 0.24 / 2 = 0.06 m/s.

The controller estimates wheel speed using a **100 mm wheel diameter** and **4,680 counts per revolution**. It integrates the measured speeds using the midpoint heading. The five CSV fields are `x_m,y_m,heading_rad,left_mps,right_mps`.

| Arduino pin assignment | Left | Right |
| --- | --- | --- |
| Encoder A / B | D2 / D4 | D3 / D5 |
| Motor PWM | D6 | D9 |
| Direction 1 / 2 | D7 / D8 | D10 / D11 |

Check that the board supports external interrupts on D2 and D3 and PWM on D6 and D9. The pin map and geometry reflect the original firmware. The host application and motor driver wiring are outside this repository.

## Run the desktop checks

From the repository root, run either command independently.

| Command | What it checks |
| --- | --- |
| `sh tests/run.sh` | All three sketches with a C++11 compiler. Checks wheel targets, odometry, PWM output, encoder reporting at 50 ms and timer rollover. |
| `node tests/demo.cjs` | The offline demo with Node.js 18 or newer. Checks motion presets, playback and CSV output. |

The tests simulate Arduino inputs and browser controls. Board compilation, serial timing on real hardware and physical motor behaviour still need separate checks.
