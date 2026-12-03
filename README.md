# SO-ARM 102 Viam module

Viam module for the [Robonine SO-ARM 102](https://github.com/roboninecom/SO-ARM102) robot arm,
built on Feetech STS servos.

Module ID: `robonine:so-arm102` in the [Viam registry](https://app.viam.com/registry).

## Models

| Model | API | Status |
|---|---|---|
| [`robonine:so-arm102:arm`](robonine_so-arm102_arm.md) | `rdk:component:arm` | in progress |
| `robonine:so-arm102:gripper` | `rdk:component:gripper` | planned |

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
