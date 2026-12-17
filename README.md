# Fiducial Marker Localization Test Bench

A motorised ground-truth test bench for measuring how accurately a camera-based fiducial-marker localization system recovers its own pose.

BSc thesis project, Mechatronics Engineering, University of Padova (DTG), academic year 2023/24.

<!-- Add a photo of the assembled bench here, e.g. ![The assembled bench](docs/bench.jpg) -->

## Overview

Fiducial markers such as AprilTags let a single camera recover a full 6-DoF pose relative to a known target at very low cost. They are a standard tool for UAV localization and navigation, in particular for precision landing and for flight in GPS-denied indoor environments, where a multicopter needs a metric position fix that inertial sensing alone cannot supply without drift.

The accuracy of such a system is not a constant: it degrades with range and viewing angle, and depends on sensor resolution, optics and shutter type. Before a marker-based pose estimate can be trusted inside a control loop, its error envelope has to be measured against an independent reference, and that reference must itself be more accurate and more repeatable than the system under test.

This bench is that reference. It places a camera at mechanically known, repeatable heights above a plane of AprilTags; the distance reported by the vision pipeline is then compared against the mechanical one.

## Objectives and specifications

Build a test bench for evaluating the accuracy of a fiducial-marker-based localization system as a function of the relative pose between camera and marker.

| Specification | Delivered |
|---|---|
| Positioning of the camera along three axes | Three axes, one of them motorised |
| Stability and repeatability of positioning | Stepper + lead screw, 800 steps/cm, homing against an end stop |
| Camera up to 80 cm above the marker plane | Frame reaches 80 cm |

## System architecture

The bench is two parallel chains that end in a comparison. One produces a distance that is *known*, because it is set mechanically; the other produces a distance that is *estimated*, because it is inferred from an image. The difference between them is the quantity the project exists to measure.

```mermaid
flowchart TB
  subgraph GT["Ground truth: the known distance"]
    PC["PC, serial commands"] --> ARD["Arduino Uno R3<br/>Timer ISR step generation"]
    ARD --> DRV["Stepper driver<br/>full, half and quarter stepping"]
    DRV --> MOT["Stepper motor and lead screw<br/>800 steps = 1 cm"]
    MOT --> CAR["Carriage and camera mount<br/>camera set to 30, 50 or 70 cm"]
    CAR -. limit switches .-> ARD
  end
  subgraph EST["Estimate: the vision pipeline"]
    CAM["Camera on the carriage"] --> V4L["v4l2_camera_node"]
    V4L -- /image_raw --> APR["apriltag_ros<br/>tag41h12 family"]
    APR -- /apriltag_detections --> BAG["ros2 bag and offline analysis"]
  end
  CAR --> ERR["Known distance minus estimated distance<br/>= localization error"]
  BAG --> ERR
```

The only closed loop is the limit-switch feedback into the Arduino, which bounds the carriage travel and defines the home position from which commanded distances are counted.

## Hardware

| Part | Notes |
|---|---|
| Frame | 5 × aluminium extrusion, 40 × 40 × 2000 mm |
| Linear axis | Sliding carriage, stepper motor, lead screw |
| Controller | Arduino Uno R3 |
| Driver | Step/direction stepper driver, full / half / quarter stepping |
| End stops | 2 × limit switch, one per end of the guide |
| Custom parts | 3D printed on a Snapmaker 2.0, modelled in Autodesk Fusion 360 |

Four families of custom parts were designed and printed: a universal base plate drilled to accept any camera adapter; per-camera adapters modelled around each camera's own mounting interface and allowing its tilt to be set; limit-switch strikers and brackets; and cylindrical sliding spacers that seat inside the profile slot.

The split between a universal plate and a small per-camera adapter is the design decision worth highlighting: adding a camera to the bench costs one small printed part rather than a redesign of the mount, which is what made a four-camera comparison practical inside a student project's time budget.

## Repository layout

```
.
├── firmware/
│   └── bench_axis/
│       └── bench_axis.ino      positioning-axis firmware (Arduino Uno)
├── docs/
│   └── thesis-presentation.pdf thesis presentation slides
├── LICENSE
└── README.md
```

Not in the repository yet: the firmware exactly as used for the measurements below, the ROS 2 launch files and configuration, and the STL/STEP files of the printed parts.

## Firmware

The positioning axis is driven by an interrupt-driven Arduino sketch in [`firmware/bench_axis/`](firmware/bench_axis/bench_axis.ino). Open the folder in the Arduino IDE and upload it to an Uno.

Commands are sent over serial at 9600 baud, one per line (the Serial Monitor's "Newline" setting works):

| Command | Action |
|---|---|
| `a` | home the carriage onto the lower limit switch, sets position 0 |
| `b` | move to the stored target position |
| `c` | stop immediately |
| `p<cm>` | set the target position in cm, e.g. `p20.5` (0 to 80) |
| `v<steps/s>` | set the cruise step rate, e.g. `v1200` (200 to 2500) |
| `?` | print status |

Invalid input is rejected with a line starting with `error:` and changes nothing. When a motion ends the firmware prints `homed`, `arrived`, `stopped by limit switch` or `homing failed: <reason>`, so an acquisition script can wait for that line instead of a fixed delay. `a` and `b` are refused while the axis is moving.

**Design notes**

- Step pulses are generated from a Timer1 compare-match ISR, not from delays in `loop()`. The pulse train is therefore regular regardless of what the main loop is doing, and carriage position stays a deterministic function of the number of pulses issued. That property is what the measurement rests on.
- Timer1 rather than Timer0: Timer0 backs `millis()`, `micros()` and `delay()`, and reconfiguring it silently breaks all three.
- Moves follow a trapezoidal speed profile (start at 200 steps/s, accelerate at 4000 steps/s² to the cruise rate, decelerate before the target). The axis is open loop, so a step lost to a hard start or stop would be an error in the ground truth that nothing reports.
- Homing runs in three phases: fast approach, 2 mm back-off, slow final approach at 200 steps/s. The zero is always taken at the same slow speed, so it does not depend on the cruise rate.
- The limit switches are polled and debounced inside the ISR, not latched by an edge interrupt. An edge-triggered latch was the original failure mode: contact chatter on release produced extra rising edges, the stop flag was re-asserted after being cleared, and the axis stayed blocked. A debounced level read cannot stick, because the flag always follows the real state of the contact. An RC low-pass filter (τ ≈ 221 µs) on the switch signal addresses the same problem in hardware.
- A limit switch blocks motion towards itself only. Moving away from a pressed switch is always allowed, so the carriage can never be trapped against an end stop.
- Position is tracked as a signed step count from home, incremented on the rising edge of STEP only.

**Before taking measurements**

1. Set `LIMIT_ACTIVE_HIGH` to match the real wiring of the switches.
2. Calibrate `STEPS_PER_CM`: command a long move, measure the real travel, and scale the constant. Every distance the bench reports depends on it.
3. Check that the motor starts cleanly at `STEP_RATE_START` and does not stall during acceleration; lower `ACCEL` if it does.

The firmware in this repository is a later refactor of the one used for the measurements below, and has not yet been re-validated on the bench.

## Acquisition pipeline

Acquisition runs under ROS 2:

```
camera ──> v4l2_camera_node ──/image_raw──> apriltag_ros ──/apriltag_detections──> ros2 bag
```

`rqt_image_view` is used for live inspection during setup. Markers are AprilTags of the standard `tag41h12` family; three tag IDs (400, 1000, 1001) are present simultaneously, so several independent detections can be compared from the same frames and the same lighting.

## Experimental results

Measurements were taken at three nominal heights, with 300 samples per tag per height. Distances are reported along the camera's optical axis, which is why the raw values carry a negative sign. Only the camera-to-marker distance was characterised; orientation error was out of scope.

Four cameras were compared on specification; two were taken through the full campaign.

| Camera | Resolution | Frame rate | Field of view | Interface |
|---|---|---|---|---|
| Intel RealSense D435 | up to 1280 × 720 | up to 90 fps | 87° × 58° | USB 2.0 / 3.1 Gen 1 |
| Intel RealSense T265 | 848 × 800 | up to 30 fps | 163° ± 5° per camera | USB 2.0 / 3.0 |
| Raspberry Pi Camera V2 | 3280 × 2464 | up to 60 fps | 62.2° × 48.8° | CSI-2 |
| Raspberry Pi Global Shutter | 1456 × 1088 | up to 60 fps | lens-dependent | CSI-2 |

### Intel RealSense D435

| Nominal | Tag | Mean (cm) | Std. dev. (cm) | Deviation from nominal (cm) |
|---|---|---|---|---|
| 30 cm | 400 | −29.65 | 0.39 | −0.35 |
| 30 cm | 1000 | −29.75 | 0.46 | −0.25 |
| 30 cm | 1001 | −29.91 | 0.24 | −0.09 |
| 50 cm | 400 | −50.34 | 1.18 | 0.34 |
| 50 cm | 1000 | −50.45 | 1.14 | 0.45 |
| 50 cm | 1001 | −49.70 | 0.71 | −0.30 |
| 70 cm | 400 | −65.62 | 4.30 | −4.38 |
| 70 cm | 1000 | −64.86 | 7.59 | −5.14 |
| 70 cm | 1001 | −68.73 | 2.93 | −1.27 |

### Raspberry Pi Camera V2

| Nominal | Tag | Mean (cm) | Std. dev. (cm) | Deviation from nominal (cm) |
|---|---|---|---|---|
| 30 cm | 400 | −29.69 | 0.42 | −0.31 |
| 30 cm | 1000 | −29.61 | 0.32 | −0.39 |
| 30 cm | 1001 | −29.85 | 0.44 | −0.15 |
| 50 cm | 400 | −48.32 | 2.51 | −1.68 |
| 50 cm | 1000 | −48.74 | 1.19 | −1.26 |
| 50 cm | 1001 | −49.63 | 0.06 | −0.37 |
| 70 cm | 400 | −64.82 | 6.35 | −5.18 |
| 70 cm | 1000 | −58.44 | 8.89 | −11.56 |
| 70 cm | 1001 | not detected | — | — |

### Findings

- **At 30 cm both cameras are accurate.** Every tag lands within 0.4 cm of nominal with a standard deviation under 0.5 cm, roughly 1 % relative error.
- **Accuracy collapses non-linearly with range.** Between 50 and 70 cm the error grows by roughly an order of magnitude and the spread grows with it: the D435's standard deviation rises from about 1 cm to between 3 and 7.6 cm. The tag subtends fewer pixels, its corners are localised less precisely, and the pose solution degrades accordingly.
- **The D435 was the more accurate of the two at 50 and 70 cm**, at the cost of slight frame-to-frame variability.
- **The Raspberry Pi Camera V2 failed outright at long range:** tag 1001 was no longer detected at 70 cm. A detection that disappears is a different and more dangerous failure mode than one that is merely imprecise: a controller relying on it loses its position fix entirely.
- **Per-tag differences at the same height** (−1.27 cm versus −5.14 cm at 70 cm on the D435) point to the influence of each tag's position in the image and of the local lighting, rather than to a single global error figure.

## Possible extensions

The bench was built as an instrument, so it has obvious next steps:

- **Full 6-DoF error characterisation.** Only distance was measured; the same rig can characterise orientation and lateral error, and sweep viewing angle rather than range alone.
- **Automating all three axes**, turning point measurements into a dense error map of the working volume.
- **Benchmarking visual-inertial odometry against the same ground truth.** The RealSense T265 was mounted but reserved for the follow-on project: moving the carriage along a known trajectory and comparing the T265's VIO estimate against the mechanical reference turns the bench into a visual-odometry evaluation rig.
- **Extrinsic calibration validation** between a camera and a depth sensor or LiDAR.
- **Robustness testing** under controlled lighting changes, motion blur and partial marker occlusion.

## Team and contributions

Antonio Salvatore Bosco · Alessio De Pieri · Lorenzo Faoro

My own contribution covered the design and construction of the bench (the supporting structure and the custom mechanical parts, from the Fusion 360 model through printing and assembly); the whole of the motion-control software, including the Arduino firmware and the limit-switch handling and its contact-bounce fix; and bringing up the ROS environment in which the camera driver and the AprilTag detector were brought together and the detections recorded. The acquisition campaign and the analysis of the results were carried out jointly by the team.

Supervisor: Prof. Riccardo Antonello. Co-supervisor: Prof. Giulia Michieletto.

## License

MIT, see [LICENSE](LICENSE).
