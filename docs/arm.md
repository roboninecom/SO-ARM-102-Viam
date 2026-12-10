# Model `robonine:so-arm102:arm`

Joints 1-5 of the SO-ARM 102 follower arm: `shoulder_pan`, `shoulder_lift`, `elbow_flex`,
`wrist_flex` and `wrist_roll`. The gripper (servo 6) is a separate component.

The servos are Feetech STS3235, STS3250 and STS3215 on one serial bus at 1 Mbaud, IDs 1-5 by
default, set up the same way as for the [LeRobot plugin](https://github.com/roboninecom/SO-ARM-102-Lerobot).

## Configuration

```json
{
  "port": "/dev/ttyACM0"
}
```

| Name | Type | Required | Description |
|---|---|---|---|
| `port` | string | yes | Serial device of the servo bus. |
| `baud_rate` | int | no | Default `1000000`. |
| `servo_ids` | int[5] | no | Servo IDs of joints 1-5. Default `[1, 2, 3, 4, 5]`. |
| `joint_directions` | int[5] | no | `1` or `-1` per joint: the sign between servo counts and the kinematic angle. Default `[1, -1, -1, 1, 1]`, as measured on the SO-ARM 102 follower. |
| `zero_positions` | int[5] | no | Raw servo count per joint at the kinematic zero pose. Default `2048`, which `set_zero` calibrates to. |
| `speed_degs_per_sec` | float | no | Speed of the fastest joint in a move. Default `60`, maximum `400`. |
| `acceleration_degs_per_sec_per_sec` | float | no | How fast each joint ramps up to speed and back down. Default `500`, maximum about `2230`. |

## Kinematics

[`kinematics/so_arm102.urdf`](../kinematics/so_arm102.urdf) is generated from the hardware
repository's URDF by [`tools/gen_viam_urdf.py`](../tools/gen_viam_urdf.py), with one bounding box per
link for collision checking. The arm's frame ends at the wrist roll axis, with +Z pointing out
of the wrist. Attach the gripper with its `frame` parent set to the arm, see [gripper.md](gripper.md).

At the **zero pose** (all joints 0) the upper arm is vertical, the forearm and wrist are
horizontal pointing forward, and the gripper points forward along +X.

| Joint | Range (kinematic angle) |
|---|---|
| shoulder_pan | −176° … +176° |
| shoulder_lift | −133° … +91° |
| elbow_flex | −90° … +153° |
| wrist_flex | −99° … +97° |
| wrist_roll | −165° … +163° |

## Calibration

The zero pose is **not** the folded rest pose. Resting folded, the upper arm lies back on its stop
(shoulder_lift ≈ +91°) and the forearm lies forward on top of it (elbow_flex ≈ −85°).

The default `joint_directions` are `[1, -1, -1, 1, 1]`, measured on the follower: the shoulder
lift and elbow servos count against the kinematic angle.

### From the mechanical stops (recommended)

The shoulder back stop is the URDF's +91° limit and the elbow fold stop its −90° limit, so the two
joints that carry the arm calibrate without holding anything by hand. Stop viam-server first:
the tool needs the servo bus to itself.

```sh
go build -o findstop ./cmd/findstop
# Elbow: fold it onto its stop at 25 % torque, with the shoulder tilted forward of its stop.
./findstop -id 3 -dir 1 -torque 250
# Shoulder: lay it back onto its stop with the elbow folded. Nothing then swings behind the arm.
./findstop -id 2 -dir -1 -torque 350
```

Each run prints the raw count at the stop. Shift each servo's reading so the zero pose reads 2048:
for the shoulder, stop + 1035 must become 2048; for the elbow, stop − 1024 must:

```sh
./findstop -id 2 -shift <2048 - (shoulder stop + 1035)>
./findstop -id 3 -shift <2048 - (elbow stop - 1024)>
```

The pan, wrist flex and wrist roll joints have no stop near zero. Pose them by hand (pan straight
ahead, wrist straight, jaws opening sideways) and run `set_zero`, then redo the two stops above.

### By hand

1. Turn torque off: `{"command": "torque", "enabled": false}`.
2. Hold the arm in the zero pose above.
3. Run `{"command": "set_zero"}`. This writes each servo's position offset (EEPROM) so the
   pose reads 2048. It replaces a LeRobot calibration on the same servos. It refuses to run while
   any servo has torque on, so it cannot drop an arm the servos are holding.

Either way, finish by moving one joint at a time with small moves to check its direction.

## DoCommand

| Command | Effect |
|---|---|
| `{"command": "status"}` | Raw position, angle, temperature, voltage and load per servo, and `status_flags` for a servo reporting overload, overheat or voltage. |
| `{"command": "torque", "enabled": false}` | Torque off or on. On holds the current pose. |
| `{"command": "set_zero"}` | Calibrate the current pose as the zero pose (see above). |

Manual mode (`SetManualMode`) also turns torque off so the arm can be posed by hand. With a
duration it ends by itself; a later `SetManualMode` call or closing the arm cancels that timer.

A servo that reports overload, overheat or low voltage still answers with good data. The module
keeps using it, logs the condition and shows it in `status`, instead of failing every read.
