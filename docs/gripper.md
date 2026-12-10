# Model `robonine:so-arm102:gripper`

The SO-ARM 102 parallel gripper: two jaws on a rack and pinion, driven by servo 6, a classic
STS3215, on the same bus as the arm. Opening 0-85 mm.

## Configuration

```json
{
  "port": "/dev/ttyACM0",
  "closed_position": 1980,
  "open_position": 3050
}
```

| Name | Type | Required | Description |
|---|---|---|---|
| `port` | string | yes | Serial device of the servo bus, the same as the arm's. |
| `baud_rate` | int | no | Default `1000000`. |
| `servo_id` | int | no | Default `6`. |
| `closed_position` | int | after calibration | Raw servo count with the jaws closed. |
| `open_position` | int | after calibration | Raw servo count with the jaws fully open. |
| `grip_force_percent` | int | no | Torque cap while grabbing, 1-100. Default `50`. |
| `speed_degs_per_sec` | float | no | Default `180`. |
| `acceleration_degs_per_sec_per_sec` | float | no | How fast the servo ramps up to speed and back down. Default `1000`. |

Attach the gripper to the arm with a `frame` so that its origin sits between the fingertips,
131.5 mm past the arm's flange:

```json
"frame": {
  "parent": "arm",
  "translation": { "x": 0, "y": 0, "z": 131.5 },
  "orientation": { "type": "ov_degrees", "value": { "x": 0, "y": 0, "z": 1, "th": 0 } }
}
```

In this frame +Z points out of the jaws and the jaws open along Y.

## Calibration

The jaws travel about 3950 counts (347°) from closed to fully open, close to one full servo turn.
The whole travel must sit inside 0…4095 without crossing the encoder wrap. If it does, the jaws
read outside the calibrated range and `Open`, `Grab` and `set_width` refuse to move instead of
driving the jaws the long way round. On the reference
follower the closed stop reads about 4020 and the open stop about 70, with `closed_position: 4000` and
`open_position: 105`. `cmd/findstop` finds both stops at reduced torque (`-id 6 -dir 1` closes)
and shifts the reading with `-shift`.

1. `{"command": "torque", "enabled": false}`
2. Close the jaws by hand, then `{"command": "calibrate_closed"}`.
3. Open them fully, then `{"command": "calibrate_open"}`.
4. Copy the returned `closed_position` and `open_position` into the config. They take effect
   straight away until the module restarts.

## Behaviour

- `Open` opens fully at full torque.
- `Grab` closes with the torque capped at `grip_force_percent`. If the jaws stop more than 3 mm
  short of closed, it returns `true` and keeps pressing a little past the contact point.
- `IsHoldingSomething` is `true` after a successful grab, until the jaws close fully or open. Its
  `Meta` carries `width_mm`.
- `Geometries` is a box around the jaws at the present opening; `Kinematics` uses the fully open box.

## DoCommand

| Command | Effect |
|---|---|
| `{"command": "status"}` | Raw position, width, temperature, voltage and load, and `status_flags` if the servo reports a condition. |
| `{"command": "torque", "enabled": false}` | Torque off or on. |
| `{"command": "calibrate_closed"}`, `{"command": "calibrate_open"}` | Record the present position (see above). |
| `{"command": "set_width", "width_mm": 40}` | Move the jaws to an opening, at full torque. |
