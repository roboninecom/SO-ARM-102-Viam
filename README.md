# SO-ARM 102 Viam module

Viam module for the [Robonine SO-ARM 102](https://github.com/roboninecom/SO-ARM102) robot arm,
built on Feetech STS servos.

Module ID: `robonine:so-arm102` in the [Viam registry](https://app.viam.com/module/robonine/so-arm102).

## Models

| Model | API | Status |
|---|---|---|
| [`robonine:so-arm102:arm`](docs/arm.md) | `rdk:component:arm` | tested on the SO-ARM 102 follower |
| [`robonine:so-arm102:gripper`](docs/gripper.md) | `rdk:component:gripper` | tested on the SO-ARM 102 follower |

## Machine configuration

Both components share one serial port:

```json
{
  "components": [
    {
      "name": "arm",
      "api": "rdk:component:arm",
      "model": "robonine:so-arm102:arm",
      "attributes": { "port": "/dev/ttyACM0" }
    },
    {
      "name": "gripper",
      "api": "rdk:component:gripper",
      "model": "robonine:so-arm102:gripper",
      "attributes": { "port": "/dev/ttyACM0", "closed_position": 4000, "open_position": 105 },
      "frame": {
        "parent": "arm",
        "translation": { "x": 0, "y": 0, "z": 131.5 },
        "orientation": { "type": "ov_degrees", "value": { "x": 0, "y": 0, "z": 1, "th": 0 } }
      }
    }
  ]
}
```

Calibrate the arm and the gripper first: see [docs/arm.md](docs/arm.md#calibration) and
[docs/gripper.md](docs/gripper.md#calibration). The gripper positions above are
from the reference follower; each servo's offset differs, so measure your own.

## SDK example

[`examples/demo`](examples/demo/main.go) drives the arm and gripper through a short sequence with the
Viam Go SDK. It checks every pose against the arm's kinematics first, so the gripper tip stays above
the table and in front of the base:

```bash
go run ./examples/demo -address <machine>.viam.cloud -key-id <api key id> -key <api key> -dry
```

Drop `-dry` to move the arm.

## Build

```bash
make setup            # go mod tidy
make bin/so-arm102    # build the module binary
make test
```

Releases are built by Viam cloud build when a version tag (`v0.1.0`) is pushed.
The repository needs the secrets `VIAM_KEY_ID` and `VIAM_KEY_VALUE` (an organization API key).

## License

Apache-2.0, see [LICENSE](LICENSE).
