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
vendor jkrc SDK. Implements the standard `robonix/primitive/arm/*` contracts:

| contract | dir | topic | notes |
|---|---|---|---|
| `robonix/primitive/arm/joint_states` | out | `/jaka/joint_states` | arm joints (rad) + `gripper_joint` (m), ~50 Hz |
| `robonix/primitive/arm/end_pose` | out | `/jaka/end_pose` | TCP pose, base frame |
| `robonix/primitive/arm/joint_command` | in | `/jaka/joint_command` | position-only write |
| `robonix/primitive/arm/pos_command` | in | `/jaka/pos_command` | Cartesian target; IK on provider |

Frames, units and command semantics are documented in
[CAPABILITY.md](CAPABILITY.md); deployment config keys in
[config.spec](config.spec).

## Safety gate

Motion commands (`joint_command` / `pos_command`) are **rejected** while
config `motion_enabled` is false (the default) — only feedback streams. Boot
read-only first, verify feedback and estop, then enable motion in the deploy
manifest. See the staged acceptance flow in the deploy repo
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
.venv/bin/python -m unittest jaka_arm.tests.test_driver
```
