# Usage

## Building

All builds happen inside the container; the `tt-*` wrappers handle that for you.
`tt-build` takes a required component — `colcon`, `microros`, or `foxglove`:

```bash
tt-compose --profile='*' pull     # pull the prebuilt Docker images from Docker Hub
tt-build colcon --all             # full workspace incl. external modules (moveit2) — run this first
tt-build colcon                   # tabletop packages only (most common, after the first build)
tt-build colcon --clean-tabletop  # clean rebuild of tabletop packages
tt-build colcon -p tabletop_rig   # one package + its dependencies
tt-build microros                 # Teensy firmware (PlatformIO)
tt-build foxglove                 # Foxglove MoveIt plugin (.foxe -> $TABLETOP_DIR)
```

Run `tt-build colcon --all` the **first** time so the external modules (moveit2,
etc.) are built too. After that you can drop `--all` and just run
`tt-build colcon`, as long as you are only changing the tabletop packages.

See [CLI & Tooling](../guide/cli.md) for the full option list.

## Starting containers (profiles)

Services are grouped by Compose **profiles**. Bring up a whole session with
`tt-compose --profile=<name> up`:

| Profile | Brings up | Use case |
| --- | --- | --- |
| `sim` | mock UR, teensy-sim, flic-sim, eyelink-sim, rviz, foxglove, novnc | development with mock hardware |
| `real` | ur, teensy, flic, eyelink, optitrack, flir, rviz, foxglove, novnc | real hardware |

```bash
# Simulation (most common for development)
tt-compose --profile=sim up [--detach]

# Real hardware
tt-compose --profile=real up

# Status / logs / teardown
tt-compose ps
tt-compose --profile=sim logs -f [<service>]
tt-compose --profile=sim down
```

!!! tip "Pre-flight check before `--profile=real`"
    The `real` profile expects its host devices to already be present — the
    containers do not create them. A quick check before bringing the rig up
    saves a round of confusing container failures:

    ```bash
    ls /sys/class/bluetooth/   # hci0 — Bluetooth adapter for the flic node
    ls /dev/flir/              # one symlink per FLIR camera
    ls /dev/ttyACM*            # Teensy serial device (must match TEENSY_DEV in .env)
    ```

    A missing `hci0` is the common one: the Bluetooth hardware can be present
    while the kernel drivers were never loaded, and the `flic` container then
    fails with `No such device` and no `/flic` node ever joins the ROS graph.
    See
    [Real Hardware → Bluetooth adapter](real-hardware.md#bluetooth-adapter-flic-buttons)
    for the fix, and re-run `tt-env-gen` if a camera or the Teensy is missing.

Open the encrypted noVNC desktop (RViz, dashboards, and the UR simulator teach
pendant) at <https://localhost:8080/vnc.html> (replacing 8080 with the
`NOVNC_PORT` value in `.env`). From a laptop on the same network, replace
`localhost` with the rig computer's IP address; for example,
`https://RIG_HOST_IP:8080/vnc.html?autoconnect=true`. Connect Foxglove
separately at `ws://localhost:8765`.

`tt-env-gen` automatically creates a random noVNC login, a local certificate
authority, a server certificate for the rig's current names/IP addresses, and
an X11 cookie under the git-ignored `.novnc/` directory. To see the login and
current URLs, run:

```bash
tt-novnc-security show
```

Before first use from a laptop, securely copy `.novnc/ca.crt` to it and import
that public certificate into the laptop's trusted root certificate store. Do
not copy `.novnc/ca.key`, `server.key`, or `credentials`. A browser exception
still encrypts the connection, but importing the CA also lets the browser
verify it is talking to this rig rather than an impostor.

To replace a disclosed password, run `tt-novnc-security rotate-password` and
then recreate the `novnc` container while no task is active. The web page and
WebSocket accept TLS only and require HTTP authentication. The underlying VNC
and X11 listeners are also authenticated; VNC is restricted to localhost.

## Foxglove visualization

The `foxglove` service exposes a [Foxglove](https://foxglove.dev/) WebSocket
bridge at `ws://localhost:8765`. Open the Foxglove app (web or desktop), choose
**Open connection → Foxglove WebSocket**, and enter that URL (replace the port
if you changed `FOXGLOVE_PORT` in `setup.bash`). See the
[Foxglove documentation](https://docs.foxglove.dev/docs) for the full
visualization workflow.

### Layout configs

Foxglove lets you save and restore panel arrangements as **layout** JSON files.
To import a layout:

1. Open Foxglove (web or desktop) and connect to the WebSocket bridge.
2. Click the **layout** icon (top-left panel selector) → **Import from file…**
3. Select a `.json` layout file and confirm.

Two sample layout JSON files have been provided in the `share/foxglove/`
directory: `planning-scene-layout.json` and `cameras-layout.json`.
The former includes a panel for the planning scene as well as six
small panels for each Flir camera feed. The latter has the same
six cameras but also a plotting panel to verify that the Teensy
sync pulse is being seen on the camera meta-data topics.

### MoveIt converter plugin (`.foxe`)

To visualize MoveIt planning scenes, install the bundled Foxglove extension.
Build and package it with:

```bash
tt-build foxglove                            # writes to $TABLETOP_DIR
tt-build foxglove -o ~/plugins               # write into a directory (keeps the packaged name)
tt-build foxglove -o ~/plugins/moveit.foxe   # write to a specific filename
```

This packages the `src/foxglove_moveit_msg_converter` extension and writes the
resulting `.foxe` file to `$TABLETOP_DIR` (the repository root) by default, or to
the `-o/--output` path — a directory (the plugin keeps its packaged name) or a
path ending in `.foxe` (the plugin is renamed to it). Install it into the
Foxglove app by opening the extensions settings and adding the local `.foxe`; see
the
[Foxglove extensions guide](https://docs.foxglove.dev/docs/visualization/extensions/introduction)
for the exact steps for your Foxglove version.

!!! warning "Keep Foxglove open and focused when a task starts"
    The MoveIt planning scene is pushed as a burst of messages at task
    initialisation.  If Foxglove is **not open and focused** (e.g. the browser
    tab is backgrounded or the app is minimised) when the task starts, it will
    miss those planning-scene updates and the 3-D scene will appear empty or
    incomplete.  Re-open the connection **before** launching a task, or trigger
    a scene refresh after connecting.

## Dev Container (VS Code)

Install the **Dev Containers** extension, run `tt-env-gen`, open the folder, and
choose **Reopen in Container**. Inside, `tt-build` and `tt-launch` work directly.
To open a shell in a non-dev service instead, use `tt-attach <service>` (see
[CLI & Tooling](../guide/cli.md)).

!!! note "GPU access in the Dev Container"
    The Dev Container runs under `$COMMANDER_RUNTIME`, which defaults to `runc`
    (CPU-only). If you need the GPU inside it, set `COMMANDER_RUNTIME=nvidia`
    in `.env`, re-run `tt-env-gen`, and rebuild/reopen the container — see
    [Setup → GPU](setup.md#gpu-nvidia-container-runtime).

!!! note
    Source changes for nodes running in *other* containers require restarting
    or rebuilding those containers to take effect.

## Running a task

Tasks are the behavioral experiments. `tt-launch` runs inside a container. The
interactive development workflow is to open a shell in the `commander` service
with `tt-attach` (or use the Dev Container) and run `tt-launch` from there:

```bash
tt-attach commander       # open a shell in a fresh commander container, then:
tt-launch tasks                                              # default foraging task, mock robot
tt-launch tasks task:=foraging_ordered robot_mode:=mock     # specific task + robot mode
```

For a real-hardware task, run the one-shot form from the host:

```bash
tt-compose run --rm commander tt-launch tasks task:=smooth_pursuit_random robot_mode:=real
```

The `tt-compose` host wrapper restarts the OptiTrack driver and requires a live
`/markers` message before it creates the task container. This repairs the stale
NatNet session left when Motive is closed and reopened, and prevents a task from
silently starting with no OptiTrack data. A direct `docker compose run` command
or `tt-launch tasks` inside an attached container bypasses this safeguard.

The one-shot form spins up a temporary `commander` container and tears it down
when the task exits.

`Ctrl-C` stops a running task. The `task` argument is a config filename (without
`.yaml`) from `tabletop_tasks/config/`; `robot_mode` is `mock` or `real`. See
[Tasks & Experiments](../guide/tasks.md) for the available tasks and how to
configure them.

Pass `rosbag:=true` to also record the session to an MCAP bag (topics from
`rosbag.yaml`); recording is off by default. See below for turning a recorded
bag into analysis-ready files.

### HDD diagnostic recording

For a full session with exact per-topic DDS loss diagnostics, configure the
host and container bag paths in `.env` and regenerate the Compose environment:

```bash
ROS_BAG_DIR_HOST=/hdd/bags
ROS_BAG_DIR_MNT=/hdd/bags:/bags
ROS_BAG_DIR_CONTAINER=/bags

bin/host/tt-env-gen
docker compose up -d --force-recreate eyelink
tt-compose run --rm commander tt-launch tasks task:=/tabletop/.cache/tabletop/foraging_real_25 robot_mode:=real rosbag:=true
```

Recreate the persistent EyeLink container whenever the bag mount changes;
otherwise it retains its old mount. The node rejects a stale `/bags/latest`
link rather than silently writing the EDF to the wrong disk.

The MCAP chunks are written under `/hdd/bags/session_<timestamp>/bag`, and
`/hdd/bags/latest` selects the newest session. Recording uses a 10 GB
double-buffered cache (up to about 20 GB of RAM) and 100 GB MCAP chunks. On the
current rig this buffers roughly 45 seconds of data and reduces chunk rollover
frequency without making a damaged file encompass the whole session.

Before a recorded real task starts, `tt-compose` samples the destination
device for five seconds. It refuses to start if competing reads exceed 5 MiB/s,
because analyzing or copying an existing bag on the same mechanical HDD can
starve the approximately 200 MiB/s recorder stream. Stop those reads and run
the same task command again.


Stop with one `Ctrl-C`. Robot control stops independently; the recorder then
asks EyeLink to drain its final samples and finish the EDF transfer before
closing the bag. CSV conversion runs separately after closure.
Wait for `Recording stopped cleanly` before closing the
terminal. Per-topic DDS loss counts remain in the launch log, and the automatic
summaries `eyelink_integrity.json` and `session_integrity.json` are saved in
the session directory. The latter compares EyeLink source counts with the bag,
checks all six image/metadata/camera-info streams, and confirms required robot
and OptiTrack topics are present.

## Converting recorded bags

Sessions are recorded as MCAP rosbags. Use **`tabletop_unbag`** (`unbag`) to turn
a bag into per-topic CSVs and decoded image files: nested fields become
dot-separated columns (`pose.position.x`), sequences become bracket-indexed
columns (`name[0]`), and image topics are decoded to image files.

`unbag` is a standalone C++ exporter with no Python/pandas/rclpy runtime
dependency. It is multithreaded, streams the bag (bounded memory, so it handles
very large camera-heavy bags), and is resumable (an interrupted run leaves valid
partial output and picks up where it left off). It is built by the normal
`tt-build colcon`:

```bash
# Export everything into <parent of BAG_DIR>/unbag/
ros2 run tabletop_unbag unbag /path/to/session/bag

# Choose the output directory; only CSV (skip image topics)
ros2 run tabletop_unbag unbag BAG_DIR -o /path/to/out --handlers csv

# Restrict to some topics; save every image as lossless PNG
ros2 run tabletop_unbag unbag BAG_DIR --topics /joint_states /eyelink/sample
ros2 run tabletop_unbag unbag BAG_DIR --handlers image --image-format png

# Re-run from scratch instead of resuming
ros2 run tabletop_unbag unbag BAG_DIR --overwrite
```

CSV output is byte-for-byte identical to the legacy Python converter, with one
intentional difference: fixed-size primitive arrays (e.g. `CameraInfo.k`) are
expanded to indexed columns (`k[0]..k[8]`). The full flag set (handler
selection, `--jobs`, `--csv-batch-size`, `--image-encoding`, resume/overwrite
semantics) is documented in `src/ros/tabletop/tabletop_unbag/README.md`.

!!! note "Legacy Python converter"
    `tabletop_unbag` was ported from a Python converter
    (`tabletop_rig.utils.rosbag`, `rosbag_to_csv`). That converter's `tt-launch`
    target has been removed and it is slated for retirement — prefer `unbag`. It
    currently survives only as the `ros2 run tabletop_rig rosbag_to_csv` entry
    point and the import used by the gaze-calibration scripts (which will move to
    `tabletop_unbag`; see `docs/fix-plan.md`).
