> [!IMPORTANT]
> **Archived / Migrated to Monorepo**: This repository has been migrated into [`syswonder/robonix`](https://github.com/syswonder/robonix/tree/dev) (`dev` branch) and is frozen for archival. All future development, bug fixes, and issues are tracked in the monorepo.
>
> - **New location**: [`primitives/arm/jaka_mini/`](https://github.com/syswonder/robonix/tree/dev/primitives/arm/jaka_mini/) (JAKA Mini arm), [`primitives/gripper/tg9801/`](https://github.com/syswonder/robonix/tree/dev/primitives/gripper/tg9801/) (TG-9801 gripper)
> - **Merged PR(s)**: [#463](https://github.com/syswonder/robonix/pull/463) (`57e323eb66`, jaka_mini arm), [#464](https://github.com/syswonder/robonix/pull/464) (`84c76a4b75`, tg9801 gripper), [#483](https://github.com/syswonder/robonix/pull/483) (`b945bcb766`, Lumi ext-IO split from `lumi` branch)
> - **Last standalone version**: `main` @ `1202f5ec55`, `lumi` @ `c6f9fc115f`
> - **Notes**: Both `main` and `lumi` branches have been split and merged into `primitives/arm/jaka_mini/` and `primitives/gripper/tg9801/` in the monorepo.
>
> **How to switch**:
> 1. Clone or pull `syswonder/robonix` (`dev` branch) and export `ROBONIX_SOURCE_PATH="$(pwd -P)"`.
> 2. In your `robonix_manifest.yaml`, replace the `url`/`branch` entry for this repository with `path: ${ROBONIX_SOURCE_PATH}/primitives/arm/jaka_mini` (and the companion split primitive directory above as needed).

# primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx — JAKA arm primitive

Robonix arm primitive for the fixed-base **JAKA Mini** 6-DOF arm with a
**TG-9801** adaptive gripper (end RS485 channel), driven over TCP by the
vendor jkrc SDK. One provider implements the standard
`robonix/primitive/arm/*` and `robonix/primitive/gripper/*` contracts:
ROS 2 topics/services for streaming and teleop, and MCP tools for the
pick stack.

## ROS 2 contracts

| contract | dir | topic | notes |
|---|---|---|---|
| `robonix/primitive/arm/joint_states` | out | `/jaka/joint_states` | arm joints (rad) + `gripper_joint` (m), ~50 Hz |
| `robonix/primitive/arm/end_pose` | out | `/jaka/end_pose` | TCP pose, base frame |
| `robonix/primitive/arm/joint_command` | in | `/jaka/joint_command` | position-only write |
| `robonix/primitive/arm/pos_command` | in | `/jaka/pos_command` | Cartesian target; IK on provider |
| `robonix/primitive/gripper/state` | out | `/jaka/gripper/state` | `GripperState`: measured gap, holding and motion state, one per acquisition round |
| `robonix/primitive/gripper/info` | rpc | `/jaka/gripper/info` | `GetGripperInfo`: width range, accepted grip forms, speed flags |
| `robonix/primitive/gripper/grip` | rpc | `/jaka/gripper/grip` | `Grip`: adaptive close |
| `robonix/primitive/gripper/open` | rpc | `/jaka/gripper/open` | `Open`: drive to the open endpoint |

## MCP contracts (pick stack)

| contract | notes |
|---|---|
| `robonix/primitive/arm/state_snapshot` | measured pose, joints, readiness, faults and motion state |
| `robonix/primitive/arm/arm_capabilities` | static capabilities; poses use the controller base frame (`base`) |
| `robonix/primitive/arm/check_pose` | controller IK + joint-limit check, no motion |
| `robonix/primitive/arm/native_move_pose` | synchronous Cartesian move (`free` = IK + joint move, `linear` = strict linear, no IK fallback); returns `{run_id, state}` |
| `robonix/primitive/arm/native_move_joints` | synchronous joint move; returns `{run_id, state}` |
| `robonix/primitive/arm/native_motion_status` | terminal state of a stored `run_id` |
| `robonix/primitive/arm/stop_motion` | abort + measured stillness |
| `robonix/primitive/arm/ensure_enabled` | one enable request + measured enabled/ready |
| `robonix/primitive/gripper/state_snapshot` | on-demand measured opening, holding and motion state |
| `robonix/primitive/gripper/info` | same contract id as the ROS 2 service, served over MCP |
| `robonix/primitive/gripper/grip` | same contract id as the ROS 2 service, served over MCP |
| `robonix/primitive/gripper/open` | same contract id as the ROS 2 service, served over MCP |

Moves are executed synchronously inside the MCP call: the run is complete
when `native_move_*` returns, and `native_motion_status` reports the stored
terminal state. The two `state_snapshot` contracts share one MCP tool name:
it returns the union of arm and gripper fields, so either consumer reads its
own keys; `holding` is true for the device's holding **or** slip-monitoring
state.

`gripper/move` and `gripper/stop` are deliberately not declared — the
TG-9801 has neither a verified absolute-width command nor a halt command.
`gripper_joint` stays in the arm joint stream as a compatibility view for the
deployed skill and URDF; new consumers should use the gripper contracts.

Frames, units and command semantics are documented in
[CAPABILITY.md](CAPABILITY.md); deployment config keys in
[config.spec](config.spec).

## Safety gate

Motion commands (`joint_command` / `pos_command`, the `native_move_*` MCP
tools, and the gripper `grip` / `open` services and tools) are **rejected**
while config `motion_enabled` is false (the default) — only feedback,
metadata (`gripper/info`, `arm_capabilities`, `check_pose`) and the
`stop_motion` / `ensure_enabled` tools remain available. Boot read-only
first, verify feedback and estop, then enable motion in the deploy manifest.
See the staged acceptance flow in the deploy repo
(`robot-jaka-mini_with_tg9801_gripper`).

## JAKA SDK binaries

The aarch64 jkrc SDK (`jkrc.so`, `libjakaAPI.so`, pyV2.1.7.0) ships in this
repository — Apache-2.0, added unmodified from the JAKA official download;
see [NOTICE](NOTICE) and `jaka_arm/jaka_sdk/LICENSE`.

For other platforms (`x86_64-linux-gnu`, `windows`), download the SDK from
the JAKA official download page and place both files under
`jaka_arm/jaka_sdk/<platform>/`; `scripts/build.sh` fails fast with these
instructions when they are missing.

## Build

```bash
rbnx build -p /path/to/primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx
```

Creates a package-local venv (`--system-site-packages`, so system rclpy is
visible), generates gRPC/MCP/ROS 2 types, and colcon-builds the ROS 2
message overlay that `scripts/start.sh` sources.

## Tests

```bash
.venv/bin/python -m unittest jaka_arm.tests.test_driver jaka_arm.tests.test_gripper \
    jaka_arm.tests.test_gripper_contract
```
