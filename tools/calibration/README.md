# Exporting a calibrated Flexiv robot USD

**You do not need this tool to run the simulation app.** The app
calibrates every robot itself once it connects, without writing any files; see
[Robot calibration](../../README.md#robot-calibration) in the main README.

Use this tool when you want a USD file that carries one robot's per-unit
kinematic calibration, to use outside the simulation app, e.g. in your own
Isaac Sim scenes. It pulls the robot's calibration through RDK, the same way
the simulation app does, and saves it into a per-robot copy of the robot's USD.

## Requirements

The tool does not need Isaac Sim. Install its dependencies into any Python 3:

```
python3 -m pip install flexivrdk usd-core pyyaml
```

- `flexivrdk` — connects to the robot. Use the version that matches the robot's
  software, e.g. 1.9 for Elements Studio v3.11.x.
- `usd-core` — provides `pxr` for editing the USD.
- `pyyaml` — reads the kinematics YAMLs.

RDK must be able to reach the robot: Remote Mode (*Ethernet*) must be on in
Elements Studio, and for a simulated robot, it must be connected to the
simulation app.

The nominal kinematics template that RDK fills in is the robot's
`kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout the source USD
comes from (`assets/` by default).

## Usage

From the root of this repo, pass the robot's serial number. The source USD is
the bundled asset for that model in `assets/usd/`:

```
python3 tools/calibration/export_calibrated_usd.py --robot-sn "Rizon4-000001"
```

Pass `--usd <path>` to calibrate a specific USD instead of the bundled one. The
Isaac Sim container (`launch_isaac_sim.sh`) mounts this repo read-only, so run
the tool on the host. For all options, run
`python3 tools/calibration/export_calibrated_usd.py --help`.

### Output

The source USD is not modified. The tool writes a copy named after the robot
as the simulation app names it in Isaac Sim (the serial number without spaces,
and `_` for `-`), with the same internal layout, into `calibrated/` (or
`--out-dir`), which git ignores:

```
assets/usd/rizon_4/            <- source (unchanged; keeps geometries.usd)
calibrated/Rizon4_000001/      <- calibrated copy
  Rizon4_000001.usda              (the calibrated USD)
  Rizon4_synced_kinematics.yaml   (the values that were applied)
  payloads/ ...                   (no geometries.usd -- shared from the source)
```

The meshes (`geometries.usd`) are shared through a relative path, not
duplicated, so each copy is ~100 KB. If the base asset changes, re-run to
regenerate.

You can also point a simulation app config's `usd:` at the calibrated copy. The
app still pulls and applies the robot's calibration once it connects, which
gives the same result.

## Supported models

The 7-DoF Rizon series (Rizon 4, 4s, 10, ...). The simulation app supports the
same models.

## How it works

The calibration code is shared with the simulation app, in the `flexiv_isaac`
package at the root of this repo:

- `flexiv_isaac/kinematics_sync.py` pulls the calibrated kinematics through RDK.
- `flexiv_isaac/calibration.py` writes them into the USD's link poses and joint
  anchors. The simulation app applies them as overrides on one robot's prims,
  and this tool saves them into the per-robot copy.

The tests in [test/](test/README.md) check both against reference URDFs and
the expected flange poses, from the calibration fixtures of Flexiv Sim Assets.
