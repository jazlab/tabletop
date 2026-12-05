# tabletop_py

ROS-independent Python utilities: eye-gaze estimation/tracking, the Flic
button client, and shared helpers. This package never imports ROS — it is
wrapped by `tabletop_rig` nodes and also exposes the `tt-gaze-*` and
`tt-flic-scapy` command-line tools.

## Gaze estimation — `tabletop_py.gaze`

For new studies use the [pupil-corrected pursuit workflow](../guide/pupil-corrected-gaze.md):
train on movement, score held-out fixations, and report Euclidean 3D RMSE.

::: tabletop_py.gaze.pursuit_alignment
::: tabletop_py.gaze.pupil_corrected

**Legacy reference only:** the old calibration, preprocessor, train and predict
commands are deprecated. The old preprocessor's timestamp test can pass a
frozen clock. Historical `rmse` values from these commands averaged axes; do
not compare those values with 3D RMSE. New legacy runs use 3D RMSE and
distinct `held_out_` and `all_rows_` file prefixes. The old sync aligner can
mispair pulses and write offset-only times despite drift; the standalone
checkerboard utility's reprojection score understates error. Neither is a
recommended validation tool. The EDF reader itself is **not** deprecated.

::: tabletop_py.gaze.calibrate
::: tabletop_py.gaze.preprocess
::: tabletop_py.gaze.train
::: tabletop_py.gaze.predict
::: tabletop_py.gaze.visualize
::: tabletop_py.gaze.models
::: tabletop_py.gaze.edf
::: tabletop_py.gaze.utils
::: tabletop_py.gaze.syncer
::: tabletop_py.gaze.sync_aligner
::: tabletop_py.gaze.optitrack_to_sync
::: tabletop_py.gaze.calibrate_camera
::: tabletop_py.gaze.roi_bound_finder

## Flic buttons — `tabletop_py.flic`

Client for the Flic Bluetooth buttons used as the subject's response device.
`scapy_client` is a raw BLE sniffer that reports button presses with minimal
latency. (The older `flicd`-daemon client and the `piano` demo were retired —
see `deprecated/flic-button/`.)

::: tabletop_py.flic.scapy_client

## Shared utilities — `tabletop_py.utils`

::: tabletop_py.utils.common
::: tabletop_py.utils.mesh
::: tabletop_py.utils.dbm_sqlite3
