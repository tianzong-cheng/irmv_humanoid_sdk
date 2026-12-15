# Pico teleoperation simulation profile

A Sim-only four-layer profile for the 25-axis fixed-neck robot. The
application ships no local policy; an external producer (the Pico bridge)
publishes `ExternalTarget` frames on `irmv/v1/external_target`. This directory
is not a Real deployment.

`model.json` keeps the repository's `irmv_v3_fixed_neck.urdf` and widens every
joint position range by 20% around its midpoint. `simulation.json` is the
preparation preset: `sim_launch.py` prepares a private asset snapshot from it.
Use a fresh run directory and the pinned simulation interpreter:

```bash
python3 tools/sim_launch.py \
  --config config/irmv_fixed_neck/pico_teleop_sim/run.json \
  --simulation config/irmv_fixed_neck/pico_teleop_sim/simulation.json \
  --runtime build/robot_runtime \
  --application build/application \
  --python /path/to/simulation-venv/bin/python \
  --viewer --no-shadow
```

The profile uses DDS domain 225 on `lo`, binds `t` to entering External, and
disables the entry continuity guard. Target positions are not bounded by the
runtime; initialization uses a 0.2 rad position tolerance and a 6 s deadline.
These are bring-up relaxations for simulation only; measured position/velocity
protection and the absolute command bounds remain configured. Do not reuse this
profile on hardware.

The prepared low-face-count mesh variant used during debugging is a local
optimization and is not part of this directory; regenerate assets with
`prepare_simulation_asset.py` instead of committing them.
