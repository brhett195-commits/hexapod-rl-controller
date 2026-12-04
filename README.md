# Hexapod RL controller

Android app that walks my hexapod with a trained neural-network policy. I trained the policy with reinforcement
learning in my own MuJoCo-based simulator, exported it to ONNX, and this app runs it on the phone that rides on
the robot.

Every control tick the app reads the phone's IMU, builds the observation, runs the policy with ONNX Runtime, and
sends the 18 servo pulses to a Pololu Maestro over USB. You drive it with W A S D from a browser on the same Wi-Fi;
the phone serves the page.

The earlier hand-written version (inverse kinematics, no learning) is
[hexapod-ik-controller](https://github.com/brhett195-commits/hexapod-ik-controller). Videos are on
[rhettbrewer.dev](https://rhettbrewer.dev).

## How it's checked

The simulator records a "golden" run: the observations it saw and the actions it took. The Kotlin control loop has
to reproduce that recording before the app will power the legs, so a bug in the port shows up as a failed test
instead of a robot slamming a leg into its limit.

- `./gradlew testDebugUnitTest`: the controller against the golden recording, the Maestro's byte protocol, IMU
  handling, the key state and the supervisor's stops.
- `./gradlew connectedDebugAndroidTest`: the same golden test on the phone, with the real `policy.onnx`.

## Layout

| Path | What's there |
|---|---|
| `robot_package/` | The exported policy: `policy.onnx`, `motion.json` (the base walking motion the policy corrects), `robot_config.json` (joint order, limits, servo map, IMU axes), `golden_test.json`, and `reference_controller.py`, the Python control loop the Kotlin code ports line for line |
| `app/.../control/` | Control loop, calibration, sensor checks, and the supervisor that stops the robot |
| `app/.../robot/` | The controller port, ONNX policy, config loading, golden replay |
| `app/.../servo/` | Pololu Maestro USB protocol |
| `app/.../imu/` | Phone IMU reading |
| `app/.../web/` | The control page and its server (NanoHTTPD + WebSocket) |

## Running it

Open the folder in Android Studio, connect the Maestro to the phone over USB, and run. Keep the feet off the ground
the first time and check every servo's direction on the jog screen: a reversed servo will drive its leg hard into
the stop.
