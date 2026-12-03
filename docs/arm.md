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
| `joint_directions` | int[5] | no | `1` or `-1` per joint: the sign between servo counts and the kinematic angle. Default all `1`. |
| `zero_positions` | int[5] | no | Raw servo count per joint at the kinematic zero pose. Default `2048`, which `set_zero` calibrates to. |
| `speed_degs_per_sec` | float | no | Speed of the fastest joint in a move. Default `60`, maximum `400`. |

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

1. Turn torque off: `{"command": "torque", "enabled": false}`.
2. Move the arm by hand to the zero pose above and hold it there.
3. Run `{"command": "set_zero"}`. This writes each servo's position offset (EEPROM) so the
   pose reads 2048. It replaces a LeRobot calibration on the same servos.
4. Move one joint at a time with small joint moves, and flip its entry in `joint_directions` if
   it turns the wrong way.

## DoCommand

| Command | Effect |
|---|---|
| `{"command": "status"}` | Raw position, angle, temperature, voltage and load per servo. |
| `{"command": "torque", "enabled": false}` | Torque off or on. On holds the current pose. |
| `{"command": "set_zero"}` | Calibrate the current pose as the zero pose (see above). |

Manual mode (`SetManualMode`) also turns torque off so the arm can be posed by hand.
