# IRMV Studio

The workbench is a local web page and a local service for looking at the
experiments the SDK already records. It never commands the robot, never starts
or stops an SDK process, and never rewrites a run. All data comes from the
reader's committed files; the live tail is a temporary, bounded view.

## Start

For the installed Real deployment, follow [Live Studio on the robot
host](../packaging/README.md#live-studio). The SDK stays in `irmv-dds`;
its `--web` flag feeds a separate host service rather than launching Studio.

1. Enable the recorder in the SDK config. The workbench needs the runtime's
   `run_*` directory; the application's `app_run_*` stream is optional:

   ```json
   "telemetry": {
     "recorder": {
       "enabled": true,
       "sample_hz": 100,
       "queue_capacity": 256,
       "directory": "/data0/<user>/records"
     }
   }
   ```

2. Start the runtime and application in the usual order. To feed the live tail,
   export one socket path for both processes. The launcher option does exactly
   this and does not start the service:

   ```bash
   python3 tools/sdk_launch.py --config config/fake/run.json --domain 3 \
     --web-telemetry-socket /data0/<user>/web/live.sock
   ```

   Start the two processes by hand instead:

   ```bash
   export IRMV_WEB_TELEMETRY_SOCKET=/data0/<user>/web/live.sock
   build/robot_runtime --config config/fake/run.json --domain 3
   build/application  --config config/fake/run.json --domain 3
   ```

   The environment is read once at startup. Without it the recorder makes no
   live envelope; committed recording is unchanged.

3. Start the service on loopback only:

   ```bash
   python3 -m tools.experiment_web \
     --records-root /data0/<user>/records \
     --data-dir /data0/<user>/web-data \
     --reader build/web_record_query \
     --port 8765
   ```

   It prints `http://127.0.0.1:8765/`. Open that URL. The first page sets an
   HttpOnly, SameSite cookie; API calls without it are refused. Layouts are
   written under `--data-dir/layouts/` with atomic replacement. The service's
   live datagram defaults to `<data-dir>/live.sock`.

4. Stop the service whenever you like. It owns no SDK process, holds no device
   lock and has no endpoint that starts, stops or signals one.

The local HTTP server closes each connection after its response. Idle browser
keep-alives must not occupy all eight admission slots and block JavaScript
module loading or API requests. Server-code fixes require restarting the web
service, unlike frontend-only changes; refreshing a page alone is insufficient.

## Installing

The default build is unchanged. To install the workbench with the SDK:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DIRMV_BUILD_EXPERIMENT_WEB=ON
cmake --build build -j2
cmake --install build --prefix /tmp/irmv-sdk
```

The prefix then holds:

|Path|Content|
|---|---|
|`bin/irmv_experiment_web`|Installed entry point|
|`bin/web_record_query`|Read-only JSONL bridge|
|`share/irmv/experiment-web/experiment_web/`|Python service package|
|`share/irmv/experiment-web/web/`|Static workbench|

`irmv_experiment_web` resolves its reader, package and assets relative to its
own prefix; it does not need the source tree, and it does not link or need ONNX
Runtime. A missing reader or asset is named explicitly.

## Choosing an experiment

One host controls one robot. **View live** opens the current runtime experiment
immediately. While following live, the window shows the latest ten seconds;
before ten seconds are available it grows with the experiment. **Follow latest**
restores that ten-second window after reviewing or zooming. It never opens a
source picker. The adjacent status describes telemetry availability, not robot
health. Without a readable live runtime the button is disabled. Application-only
telemetry does not count as a live experiment. Conflicting runtime streams are
reported instead of selecting one arbitrarily.

**History** opens a recording browser without leaving the charts. It lists
runtime experiments, not individual application streams. Search by name or
start date, or use **Refresh** to rescan. The newest known start comes first;
start times come from the recorder directory's host-clock timestamp, never from
monotonic sample times. Renamed directories may show an unavailable start time.
Rows include recorded duration and recording/completion status; unreadable rows
show the reason and cannot be opened. **Replay** opens saved data; the current
 replay is marked **Viewing**. Escape or the close button dismisses the browser
 and restores focus to History. No recording is opened automatically.

Run selectors in the local API are validated run-directory names. The service
keeps the catalog between changes by revalidating directory names and
`meta.json`/`index.json` stats, so replaying one run does not rescan every
experiment. Opening a runtime asks the service once for matching application
streams; metadata clock/boot filtering and the application index identity
summary avoid reading unrelated velocity streams.

Opening a different experiment clears charts, cursor and diagnostic details.
Reopening the same experiment retains charts. Saved layouts remain available
to load explicitly; missing signals remain visible as placeholders.

Runtime and application are data sources within an experiment. On opening a
runtime, the workbench checks application streams using the service's
boot/runtime/session association. A single verified match is included
automatically. **Experiment data sources** shows the selected sources and lets
you select from verified matches or use runtime data alone. Multiple matches
require selection; unrelated application streams are never offered. An
association check failure cannot replace the current view with a mismatched
stream. If a candidate cannot be checked, runtime data remains available and the
source details explain that the check was incomplete.

Pausing, seeking or zooming a live experiment keeps it selected while you
review. **Follow latest** returns to the tail. A disconnected stream shows
**Offline** and retains chart data. Catalog updates never switch the selected
experiment. These controls only change displayed data; they never start, stop
or command the robot.

## Bench maintenance

**Bench maintenance** is a read-only measured pose view in every Real or Sim
runtime mode. It adds no command endpoint or restart control. The robot
description and IMU mounting are declared once in the model layer, not on the
command line:

```json
{
  "urdf_path": "../assets/robot.urdf",
  "imu_link": "imu_link"
}
```

`urdf_path` resolves against the file that declares it. The URDF's own
directory is the bundle root, unless the configuration widens it one level: a
Sim preparation profile whose URDF lives in `urdf/` beside `meshes/`, or a
URDF that declares `package://` meshes, uses the package root, the URDF
directory's parent. The root is never widened to `/`. The root is
canonicalised, the URDF must stay inside it, and the whitelist still contains
only the exact referenced assets. Relative paths resolve against the URDF
directory, `file://` paths name absolute files, and
`package://<package>/<path>` resolves to `<root>/<path>`; every referenced
mesh must stay inside the root. A missing or escaping asset makes the pose
view explicitly unavailable; the service serves only the exact referenced
asset files, through an authenticated `/bench-asset/<path>` route. No other
file in the bundle is reachable, and no
asset is loaded from outside the localhost service. The server allows only
`.stl` and `.obj` mesh references, serves their bytes as
`application/octet-stream` with `X-Content-Type-Options: nosniff`, and opens
each request from the asset root resolved for that reference with no symlink
following and a regular-file check. The browser renders the local geometry itself:
binary and ASCII STL and OBJ meshes are parsed, box, cylinder and sphere visuals
use their exact URDF shapes, and any other mesh format is refused with an
explicit unavailable reason rather than replaced by a placeholder. Parsing is
bounded; no external browser asset or library is loaded.

Parsing runs in a dedicated module worker and uploads each mesh once as a
static WebGL buffer; a frame only updates per-link transforms. Mesh visuals are
display-simplified once per asset with deterministic vertex clustering to at
most 20,000 triangles per mesh (the numeric pose, joint measurements and
primitive shapes stay exact); this keeps software WebGL near the 10 Hz pose
target instead of blocking on the full 1.6-million-triangle model. The view
polls the coupled bench state every 100 ms (10 Hz target), repaints only when
`stamp_us`/`state_seq` changes, and abandons mesh loading when the page is
left. Without WebGL the view shows the measured skeleton, axes, labels and
bounded primitive shapes and labels the caption `Skeleton only`; it never falls
back to per-triangle Canvas drawing. A world-horizontal reference grid is drawn
at the lowest robot geometry, in WebGL when meshes are available and in the
overlay otherwise, so IMU tilt is readable against the ground plane.

`imu_link` names the URDF link rigidly carrying the IMU. It is required when the
recording metadata says the IMU axis frame is `unknown`, because the runtime
never guesses it. The documented convention is: the runtime's
`orientation_rpy` is roll, pitch, yaw in radians and describes that link's
body-to-world orientation, `R = Rz(yaw) * Ry(pitch) * Rx(roll)`. The link name
is a declaration about the robot, not a measurement of the mounting; an unknown
link is refused at startup. The Sim backend is identified by `backend: "sim"`;
its simulated IMU frame is the model-declared `imu_link`, with no default frame
when the model declares none.

The page sends no request or device command and shows no Bench key prompt;
the Bench key remains the configured SDK terminal binding (default `b`, or the
remapped binding). Closing or reloading the page never unlocks the latch.

The pose needs a fresh Real or Sim sample and valid IMU orientation in a
known frame. During Real Boot or Fault, Studio can display a partial pose
when at least one angle is valid. The message names unavailable joints.
For drawing only, each unavailable joint uses a 0° reference. Orange marks
links whose world transform depends on that reference, including descendants.
A new valid sample replaces the reference immediately. All other modes
require valid angles for every mapped joint. Neither the execution
mode nor `bench_ready` gates rendering: in Bench, missing Bench readiness is
reported separately from the pose, and a Sim message names simulated evidence
instead of physical standby. If no pose can be computed or telemetry stops,
the last valid pose is greyed and marked as no longer current. A new run cannot
inherit the previous run's pose, and a Real pose never carries into Sim or the
reverse.

Freshness is judged on the selected newest sample; retransmissions and
reordered older rows never renew it. A Real sample requires verified same-host
monotonic clock metadata and a matching boot ID; an unavailable or foreign
clock is not treated as fresh. A Sim sample uses its own payload contract: a
decimal `host_stamp_us` capture time on `CLOCK_MONOTONIC` and a `host_boot_id`
equal to the service host's boot ID. The logical simulation timestamp is not
host time and is not compared with the service clock. A missing, blank or
foreign host boot ID, or a missing capture time, fails closed; a future capture
time or a receive/capture age beyond the freshness window is expired. The
browser expires the pose even if a request is still hanging.

The browser view is sampled and can lag the runtime tick. It is not a PWM
acknowledgement or a safe-to-touch signal. Physical isolation and mechanical
support remain independent prerequisites. A Sim pose, Sim Bench key hint and
Sim Bench readiness are simulated evidence about the simulated robot; they are
never measured hardware or a physical standby claim.

URDF joint names must match the runtime joint layout exactly. For a parallel
ankle, the active layout may be direct motor: the view never relabels
direct-motor values as logical joints. When the runtime supplies the optional
complete trio `bench_pose_joints`, `bench_pose_measured_q` and
`bench_pose_joint_valid`, those SDK-resolved logical-joint coordinates are
used; an incomplete trio, an unknown name or a missing measurement makes the
view unavailable. Without the trio, the normal runtime `joints`/`measured_q`
layout is used. For a logical-joint-configured ankle that is already the solved
output coordinate; a direct-motor layout whose URDF names logical joints
remains an explicit unresolved-mapping state.

## Chart interaction

- Drag horizontally in a plot to select a shared time range for every chart.
  Value ranges stay fixed. Hold **Ctrl** before dragging vertically to zoom
  only that chart's value axes; the shared time range stays unchanged. The
  selection band fills the unused direction, and Escape cancels either mode.
- Drag a signal into a chart to overlay it, or onto an edge to split the view.
  Drag the legend area to move the chart. Removing the last curve closes it.
  Live data refreshes redraw plots without replacing drag targets or legend
  buttons, so dropping and removing curves remain available while following.
- Legends identify each curve by joint/source, signal and unit, using the same
  color and line style as the trace. Hover a legend entry to
  emphasize its trace; use its close button to remove that signal.
- A run that declares parallel bindings shows each binding as one group with a
  **Direct motors** subgroup and a **Logical joints** subgroup. Both subgroups
  always appear; the binding's control mode is a group label, never a filter.
  Each subgroup has the binding's two ordered axes, and every axis exposes the
  same **Position** [rad], **Velocity** [rad/s] and **Feedback torque** [Nm]
  signals with the same invalid-value gap semantics. A source badge in the
  signal tree and chart legend names where that axis came from: **Real
  feedback**, **SDK-derived** (estimated by the SDK solver, not measured),
  **Simulation engine feedback**, or **Simulation engine solved**. A Real run
  that recorded raw rotor diagnostics exposes them under the direct motor's
  optional **Raw rotor details**: rotor position [rad], velocity [rad/s] and
  current [A]. They are a per-motor drill-down, not one of the symmetric axis
  signals, are committed history only, and an unavailable rotor publishes no
  values instead of zeros. They are never fabricated as logical-axis fields.
  Switching between direct-motor and logical-joint control keeps the canonical
  signal IDs and units but changes the plotted values and source badges.
- Value axes group signals automatically by physical quantity and unit. The
  unit beside each legend entry identifies its axis. Ctrl-drag adjusts all
  value axes in that chart using the same selected vertical band.
- Use the mouse wheel over a plot to zoom about the time under the pointer.
  Time zoom retains the displayed value ranges across all charts. Zooming out
  stops at the full recording; neither edge can move beyond its time coverage.
- A completed time selection pauses playback/live following. Ctrl-drag keeps
  the shared time window and live-follow setting. Press Esc to cancel, or
  simply click to leave the view unchanged.
- All displayed timestamps use seconds since the experiment's first sample,
  including chart ticks, cursor readouts and event times. Timestamp-valued
  signals use relative microseconds on their existing axes; diagnostic JSON
  timestamp fields also remain in microseconds. Queries and recordings retain
  their absolute timestamps. Live buffer changes do not move the time origin.
- Playback moves the cursor through the current window without moving the
  chart. The window follows only after the cursor passes its right edge, and
  playback stops at the end of the experiment.
- Range queries include neighboring samples beyond the visible edges, so
  clipping shows complete line segments even between samples. Gaps and invalid
  samples still break the trace.
- The time cursor follows the pointer on the browser's animation frames using
  an independent overlay; moving it does not redraw the traces. Exact value
  lookups run at most every 100 ms with one request in flight. The readout names
  its queried time, and value dots appear only when they match the current
  cursor. Stopping the pointer still queries its final position.
- **Reset Y** at the right of a chart's legend, or a double-click in its plot,
  restores only that chart's automatic value ranges. **Reset time** in the
  playback toolbar restores the shared full time range while preserving every
  chart's displayed value ranges. View changes never alter a recording.

## Semantics

- **Two sources, never stitched by themselves.** A runtime run records the
  lower layer. The application's velocity stream is a separate directory with
  its own sampling phase. The UI includes a stream only after the service
  verifies boot/runtime/session association; it never merges by file name or
  array index.
- **Committed history is authoritative.** Range queries read the chunk index and
  verify each chunk's header and payload CRC. A corrupt chunk contributes no
  rows and is named; a truncated run says so. A live envelope is a temporary
  copy until a committed row exists, then the committed value wins.
- **Live open uses metadata first.** Studio requests `simulation_evidence=0`
  on live describe and association queries, so they do not replay the
  simulation sidecar. Signal discovery and clock, runtime and session
  association still use the normal verified metadata. Explicit full context
  queries and historical views retain the sidecar audit.
- **Fault observations are not current state.** The experiment header shows the
  first observed reasons for the newest loaded runtime fault, with detection
  time and joint name when known. The notice can come from live telemetry or
  a recording and does not imply that the runtime is still in Fault. The Events
  panel retains individual observations, measured values and limits.
- **Gaps are data.** Queue/write losses, an open run, a missing fault sidecar
  and an empty complete fault stream are different facts. `complete: false` is
  not a query failure. A missing `faults.jsonl` is an error, because the
  recorder creates it before the run starts.
- **Invalid is not zero.** A value behind a false validity flag stays the raw
  value in the record and is not drawn as a valid zero. Non-finite doubles are
  `"NaN"`, `"+Inf"`, `"-Inf"` strings and are not drawn.
- **IMU conventions are what the run states.** The IMU axis frame, order and
  gravity convention are `unknown` when the driver contract does not state
  them; the workbench displays the metadata verbatim and never transforms the
  axes.
- **Replay never commands.** The history and live views publish no DDS message.
- **Live tail is bounded.** Per run: at most 15 s and 32 MiB; globally at most
  128 MiB and 8 active runs. A refused subscription or an evicted stretch is
  reported; history is never deleted to make room. A transport sequence gap is
  counted, not invented into a recorded gap.
- **No maintenance writes.** The Bench maintenance page is a read-only pose
  view. It has no command endpoint, no restart control and no device path; the
  maintenance tool still requires its device lock and defaults to dry-run, and
  the workbench does not stop the runtime for it.

## Tests

```bash
# deterministic C++ catalog/range and live-envelope tests
ctest --test-dir build -L core --output-on-failure

# local HTTP, layouts, live store, two real Fake processes
ctest --test-dir build -R '^experiment_web_server_test$' --output-on-failure
ctest --test-dir build -R '^experiment_web_test$' --output-on-failure

# model and browser acceptance
npm --prefix web test
npm --prefix web run test:e2e

# installed prefix (option IRMV_BUILD_EXPERIMENT_WEB=ON)
ctest --test-dir build -R '^experiment_web_package_test$' --output-on-failure
```

The browser test is opt-in in CTest:

```bash
cmake -S . -B build -DIRMV_WEB_BROWSER_TESTS=ON
ctest --test-dir build -R '^experiment_web_browser_test$' --output-on-failure
```

If it is enabled but npm, the pinned Playwright package or its browser is
missing, the test fails rather than silently skipping.

## Performance Evidence

Measured on the development host (12th Gen Intel Core i7-12700H, 20 threads,
Linux, Release build), with a generated Fake record of 64 joints, 100 Hz,
180,000 rows (30 minutes, 875 MB) and 24 curves from six joints:

```bash
cmake -S . -B build-bench -DCMAKE_BUILD_TYPE=Release \
  -DIRMV_BUILD_APPLICATION=OFF \
  -DIRMV_NLOHMANN_JSON_SOURCE_DIR=$PWD/build/_deps/nlohmann_json-src
cmake --build build-bench --target web_record_query -j2
python3 tools/benchmark_experiment_web.py --iterations 5
```

|Measurement|Result|
|---|---|
|First window, bridge p50 / p95|0.78 s / 0.78 s|
|First window, HTTP p50 / p95|0.89 s / 0.89 s|
|Bridge RSS before / after the window|0.4 MB / 46 MB|
|Live source sample to service snapshot p50 / p95|1.2 ms / 3.9 ms|

The first-window target is 2 s and is met. The live target is p95 <= 250 ms;
the service side is far inside it. Browser paint is not measured by that script
because its clock origin differs; the Playwright acceptance measures the live
window's pause/follow behaviour and the visible canvas, not a paint timestamp.
The report is archived at `build/web-benchmark/report.json` (gitignored), which
records the exact machine and file sizes.

These numbers are Fake-backend evidence. They say nothing about physical motor
execution, and `send_accepted` never becomes a device acknowledgement.
