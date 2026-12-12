# CLI & Tooling

Sourcing `setup.bash` puts the `tt-*` commands on your `PATH`. They are split
by where they run: `bin/common` (both), and `bin/host` or `bin/container`
depending on context. Under the hood, the host wrappers mostly shell out to
`docker compose` (regenerating `.env` first). See
[Architecture §2.2](../architecture.md) for exactly what each one runs.

## Host commands (`bin/host`)

| Command | Description |
| --- | --- |
| `tt-compose` | Wrapper for `docker compose` with TableTop defaults (generates `.env` if missing) |
| `tt-test-offline` | Run project Python and synthetic ROS integration tests in a hardware-isolated container |
| `tt-build` | Build a component (`colcon`/`microros`) via the privileged `builder` container |
| `tt-env-gen` | Generate `.env` from `.env.example` with hardware detection |
| `tt-attach` | Open a shell in a compose service (a fresh container by default; `-e` to reuse a running one) |
| `tt-flir-reset` | Reset FLIR cameras (reload udev, factory reset, regenerate env) |
| `tt-nas-mount` | Mount/verify the configured CIFS recording share |
| `tt-recording-storage` | Select and report the opt-in recording backend |
| `tt-storage-preflight` | Check the expected recording mount and available space |
| `tt-export` | Guarded offline CSV/video export with NAS output and local scratch; see [Offline Session Export](offline-export.md) |

!!! note "Host setup"
    Real-hardware host configuration (udev rules, USB buffer size, CPU
    governor, the TableTop network, URCaps) is documented as Ubuntu 24.04
    procedures in [Real Hardware Setup](../getting-started/real-hardware.md),
    not shipped as `tt-*` commands or scripts.

## Container commands (`bin/container`)

| Command | Description |
| --- | --- |
| `tt-build` | Build a component: `colcon` (workspace) or `microros` (firmware) |
| `tt-launch` | Launch ROS 2 nodes (commander, tasks, dual_ur, …) |
| `tt-kill-ros` | Kill all running ROS 2 processes |

## Common commands (`bin/common`)

| Command | Description |
| --- | --- |
| `tt-clean` | Clean build artifacts, logs, caches, etc. (by flag) |

## Running regression tests without the rig

From an already built checkout, run `./bin/host/tt-test-offline`. It uses the
installed Jazzy overlay and local container image. For an isolated review
checkout with **matching dependencies**, run:

```bash
TABLETOP_TEST_DEPS=/path/to/built/checkout ./bin/host/tt-test-offline
```

To select a suite, append its pytest path (e.g. `tests/session_export_test.py`).
The test container has one CPU, a private network namespace with no external
network, a temporary writable directory and read-only source/dependency mounts.
It does not mount the Docker socket, GPU, recording storage or rig devices.
It tests software behavior; it does not certify hardware or calibration.

## `tt-build` components

`tt-build <component> [options…]`, where `<component>` is one of:

| Component | Builds |
| --- | --- |
| `colcon` | the ROS 2 workspace (colcon) |
| `microros` | the Teensy micro-controller firmware (PlatformIO) |

!!! note "First build"
    Run `tt-build colcon --all` once to build the external modules (moveit2,
    etc.) as well; afterwards `tt-build colcon` rebuilds just the tabletop
    packages. There is no `all` component — build `microros` separately when you need it.

### `colcon` options

```text
-c, --clean-tabletop   Clean tabletop packages before building
--clean-all            Clean the entire workspace before building
--clean-cmake          Clear CMake caches before building
-a, --all              Build all packages (tabletop + modules, e.g. moveit2)
-p, --packages-up-to   Build the given packages and their dependencies
-m, --only-modules     Build only external modules
-w, --workers N        Limit parallel workers (low-memory systems)
--build-debug          Build with debug symbols (default: release)
--clang                Use clang (default: gcc)
--linker NAME          Linker to use (default: mold)
-v, --verbose          Verbose build output
```

### `microros` options

```text
--clean                Clean the micro-ROS build directory first
--no-upload            Build only (no upload)
--compiledb            Generate compile_commands.json for IDE integration
```

## `tt-launch` targets

`tt-launch` runs inside a container — open one with `tt-attach <service>` (or use
the Dev Container), or run it as a one-shot from the host by prefixing it with
`tt-compose run --rm commander`. `tt-launch <target> [ros2 launch args…]`.
Each target maps to a single launch file — `tt-launch` is a thin `ros2 launch`
wrapper. Targets: `commander`, `tasks`,
`dual_ur`, `teensy`, `flic`, `eyelink`, `flir_no_sync`, `flir_synchronized`,
`flir_calibrate`, `optitrack`, `rosbag`, `rviz`, `moveit`.

```bash
tt-launch tasks task:=foraging_ordered robot_mode:=mock
tt-launch commander robot_mode:=real
tt-launch teensy simulate:=true
```

!!! note "No aggregate `rig` target"
    The old `tt-launch rig` (which started every subsystem at once via
    `rig.launch.py`) was retired. Bring the rig up with a Compose profile
    (`tt-compose --profile=sim up` / `=real`) — each subsystem runs in its own
    service — then run `tt-launch tasks …` on top. See
    [Usage → Starting containers](../getting-started/usage.md#starting-containers-profiles).

## Bag conversion (`unbag`)

To export a recorded session bag to per-topic CSVs and decoded images, use the
standalone C++ exporter (built by `tt-build colcon`):

```bash
ros2 run tabletop_unbag unbag /path/to/session/bag        # → <parent>/unbag/
```

Use [`tt-export`](offline-export.md) for verified session exports with fresh
outputs and offline exposure groups. The legacy Python `rosbag_to_csv` CLI is retired. See
[Usage → Converting recorded bags](../getting-started/usage.md#converting-recorded-bags),
with the full option set in `src/ros/tabletop/tabletop_unbag/README.md`.

## Python CLI tools

Installed as entry points (available after sourcing `setup.bash`):

| Command | Description |
| --- | --- |
| `tt-gaze-align-pursuit` | Preferred: align pursuit training and static test data |
| `tt-gaze-fit-pupil` | Preferred: fit pupil-corrected model and score held-out fixations |
| `tt-gaze-calibrate`, `tt-gaze-preprocess`, `tt-gaze-train`, `tt-gaze-predict` | Deprecated legacy pipeline; not the recommended analysis |
| `tt-gaze-visualize` | Visualize calibration data and predictions |
| `tt-flic-scapy` | Flic button client using a raw scapy BLE sniffer |
