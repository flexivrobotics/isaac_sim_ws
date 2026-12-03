# Calibration tests

Regression test for the calibration code the simulation app and
`export_calibrated_usd.py` share (`flexiv_isaac/calibration.py`), run in CI
(`.github/workflows/calibration-verify.yml`) in a plain Python environment — no
Isaac Sim, no robot.

## Files

The examples are the calibration examples of Flexiv Sim Assets, the `assets/`
submodule, in `assets/calibration_examples/`, shared by every simulator
Flexiv Sim Assets supports. Besides each example's calibrated kinematics and
reference URDF, `expected_fk.yaml` gives its flange poses.

The Rizon 4s example files come from one real robot (a Rizon 4s, hardware type
A02LS-P2), pulled via two RDK paths, so they carry the same calibration:

- `Rizon4_calibrated_kinematics.example.yaml` — from `Model.SyncKinematicsYAML`.
- `Rizon4_calibrated.example.urdf` — from `Model.SyncURDF`; the reference the
  applied USD is checked against.

The Enlight LL example files come from one simulated Enlight LL in Elements
Studio, whose arm adapters place the arms at y = ±0.2 m:

- `EnlightLL_calibrated_kinematics.example.yaml` — from `Model.SyncKinematicsYAML`
  on the Enlight-LL template with the `EXT_AXIS` arm adapters added.
- `EnlightLL_calibrated.example.urdf` — the URDF its controller generated, with
  the arm adapters applied; the reference the applied USD is checked against.

Scripts:

- `verify_calibration_against_urdf.py` — compares a calibrated USD against a URDF
  by forward-kinematics world poses.
- `run_ci_verification.py` — the CI entry point.

## What CI checks

For the Rizon 4s and then the Enlight LL:

1. Validates the example YAML (structure, joints, numeric fields).
2. Applies the example calibration to the asset (`assets/usd/rizon_4s` or
   `assets/usd/enlight_ll`) and cross-checks the result against the example
   URDF, failing on a mm-scale mismatch. For the Enlight LL this checks both
   arms, and so where each arm adapter mounts its arm. It also checks the
   flanges against `expected_fk.yaml`.
3. Checks that every joint of the calibrated USD is anchored where its links are,
   since the link poses alone do not show a wrong joint anchor.
4. Calibrates one of two robots referencing the asset on a stage, the way the
   simulation app does, checks it the same way, and checks that the other robot
   keeps the nominal kinematics.

The Enlight LL is checked a second time with rotated arm adapters, written into a
temporary copy of both example files, since the example's adapters only
translate.

Override the base assets with the `CALIBRATION_TEST_BASE_USD` (Rizon 4s) and
`CALIBRATION_TEST_LL_BASE_USD` (Enlight LL) env vars if needed.

## Run locally

```
python run_ci_verification.py
# or against other assets than the repo's:
CALIBRATION_TEST_BASE_USD=/path/to/flexiv_sim_assets/usd/rizon_4s/rizon_4s.usda \
CALIBRATION_TEST_LL_BASE_USD=/path/to/flexiv_sim_assets/usd/enlight_ll/enlight_ll.usda \
    python run_ci_verification.py
```
