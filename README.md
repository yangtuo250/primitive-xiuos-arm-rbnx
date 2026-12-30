# primitive-xiuos-arm-rbnx

Robonix primitive for the XiUOS seven-axis arm over direct gRPC. It provides
hardware ownership, motion gating, feedback publication and explicit
enable/disable control without requiring ROS or ROS2.

- Package: `robonix.primitive.xiuos.arm`
- Provider id: `xiuos_arm`
- Python module: `xiuos_arm`
- Backend owner: `xs_sdk`

The provider is a thin adapter over `xs_sdk`. It does not maintain a second set
of joint limits, kinematics, URDF parsing or collision geometry. The
deployment-supplied `sdk_config` is the single source for backend selection,
calibration, limits, FK/IK, FCL collision checking and safety values.

See [CAPABILITY.md](CAPABILITY.md) for the detailed capability semantics.

## Capabilities

| Capability | Mode | Transport | Purpose |
|---|---|---|---|
| `robonix/primitive/arm/joint_states` | `topic_out` | gRPC | Measured seven-joint positions and velocities |
| `robonix/primitive/arm/end_pose` | `topic_out` | gRPC | Measured TCP pose in `base_frame` |
| `robonix/primitive/arm/joint_command` | `topic_in` | gRPC | Latest-value seven-joint target stream |
| `robonix/primitive/arm/pos_command` | `topic_in` | gRPC | One base-frame Pose per stream; SDK IK/FCL and `linear_move` |
| `robonix/primitive/arm/enable` | `rpc` | gRPC | Explicit enable/disable with state readback confirmation |
| `robonix/primitive/arm/stop` | `rpc` | gRPC | Abort motion and clear the servo stream without disabling drives |
| `robonix/primitive/arm/status` | `rpc` | gRPC | Lifecycle, drive, motion, collision and backend status |

The four standard arm contracts use the Robonix global definitions. The three
control-plane capabilities are package-specific contracts under `capabilities/`.

The package deliberately does not provide `power_on` or `power_off`, end-effector
protocols, raw CAN/CAN FD access, calibration writes, path-planning services or
task skills.

## Prerequisites

1. Build `xs_sdk` with Python bindings (`XS_BUILD_PYTHON=ON`) and URDF/FCL
   collision support (`XS_WITH_URDF_COLLISION=ON`).
2. Provide a deployment `sdk_config` that satisfies `xs_sdk` and references its
   calibration, kinematics and collision resources.
3. Provide `rbnx` on `PATH` or through `RBNX_BIN`. `uv` is used when available;
   otherwise the build creates a Python virtual environment.
4. Expose the `xs_sdk` source tree through `XS_SDK_ROOT` while building this
   package. No SDK source path is embedded in this repository.

## Build

```bash
export XS_SDK_ROOT="<xs-sdk-source-tree>"
export RBNX_BIN="$(command -v rbnx)"
bash scripts/build.sh
```

The build script performs:

1. native CMake build of `libxs_sdk.so` and the `xs_robot` Python extension into
   `rbnx-build/xs_sdk`;
2. `rbnx validate`;
3. `rbnx codegen -p . --python <venv-python>`;
4. Python bytecode compilation.

Run the provider through `rbnx boot` using a deployment manifest, or directly
with:

```bash
bash scripts/start.sh
```

## Deployment configuration

`config.spec` defines the complete schema. A read-only deployment has the
following shape; the deployment environment supplies the SDK configuration
value and package location:

```yaml
primitive:
  - name: xiuos_arm
    path: <primitive-package-directory>
    config:
      sdk_config: ${XS_SDK_CONFIG}
      motion_enabled: false
```

`motion_enabled` is a deployment safety gate. Setting it to `true` permits
motion, but activation still does not enable the drives unless
`enable_on_activate: true` is also set explicitly.

Recommended operational order:

```text
activate
  -> enable(enabled=true)
  -> joint_command stream or pos_command
  -> stop
  -> enable(enabled=false)
  -> deactivate
```

`pos_command` stays disabled until all three policy values are positive:

```yaml
      pose_linear_speed_mm_s: 50.0
      pose_linear_accel_mm_s2: 100.0
      motion_timeout_ms: 30000
```

These are deployment policy limits, not claims about the arm's maximum
physical performance. Joint limits, IK and geometric collision checks remain in
`xs_sdk`.

## Consumer examples

Enable/disable and status are gRPC unary RPCs:

```python
from robonix_api import ATLAS, Transport


def rpc(contract_id, request):
    with ATLAS.connect_channel(
        consumer_id="xiuos_demo",
        provider_id="xiuos_arm",
        contract_id=contract_id,
        transport=Transport.GRPC,
    ) as channel:
        return channel.call(request)


rpc("robonix/primitive/arm/enable", {"enabled": True})
```

`pos_command` accepts exactly one Pose and returns after the SDK reports motion
completion:

```python
def one_pose(pose_message):
    with ATLAS.connect_channel(
        consumer_id="xiuos_demo",
        provider_id="xiuos_arm",
        contract_id="robonix/primitive/arm/pos_command",
        transport=Transport.GRPC,
    ) as channel:
        channel.call(iter([pose_message]))
```

`joint_command` is a latest-value stream. A producer that stops publishing for
`joint_command_timeout_ms` causes the provider to abort the servo stream. A
one-shot list may be sent with `channel.call(iter([joint_state]))`, but it is
held only until the configured timeout; sustained motion should stream targets
or use `pos_command`.

## Tests

Offline tests do not open hardware:

```bash
python3 -m unittest discover -s tests -v
```

An optional integration test against a real `xs_sdk` binding is available by
setting `XS_SDK_CONFIG` to a valid SDK configuration before running the suite.
The integration test always returns the arm to zero and disables the drives
before logout when the configured backend permits motion.

Backend validation order:

1. loopback: lifecycle, enable/disable, joint stream, Pose command and timeout;
2. simulator backend: feedback stream, motion and collision behavior;
3. hardware backend: low-speed tests with an independent emergency stop.

For hardware operation, return to the validated zero or park pose, confirm the
result, stop motion and disable the drives before logout. Disabling removes
holding torque; support the arm before disabling it.
