# AGENTS.md

Instructions for coding agents in Flexiv Isaac Sim. What the repo is and how a person uses it: [README.md](README.md). This file holds only what an agent needs on top of it.

## Helping someone use this repo

Before changing anything, ask for what the README cannot know:

* their Elements Studio version, which picks the branch or release (see the README's compatibility table) and the `flexivsimplugin` and `flexivrdk` versions;
* the serial number and model of each simulated robot, e.g. `Rizon 4-123456`, which go into the configuration file;
* whether Isaac Sim is installed natively (where) or runs in its container.

Then follow the README's quick start, and check each step before the next: `tools/check_sim_plugin_connection.py <serial>` before starting the bridge app, and `tools/rdk/joint_swing.py <serial>` after it. The person has to click in Elements Studio (*External* physics engine, Remote Mode, *Connect*); say exactly what to click, and wait for them.

## Commands

    bash setup_ws.sh <isaac_sim_root_dir>                     # native; in the container: bash setup_ws.sh
    bash launch_elements_studio.sh <package_dir>              # Elements Studio in a container, on Ubuntu newer than 22.04
    bash launch_isaac_sim.sh shell                            # Isaac Sim container, repo at /workspace (read-only)
    <isaac_sim_root_dir>/python.sh examples/follow_target_with_rmpflow.py           # needs no Elements Studio
    <isaac_sim_root_dir>/python.sh tools/check_sim_plugin_connection.py "<serial>"
    <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/<config>.yaml
    <isaac_sim_root_dir>/python.sh tools/rdk/joint_swing.py "<serial>" --amplitude 6 --cycles 3
    <isaac_sim_root_dir>/python.sh tools/rdk/contact_force_check.py --help

The first Isaac Sim start compiles shaders for several minutes with the window frozen. Don't kill it.

## Layout

* `examples/`: the bridge app and one configuration file per setup (single arm, multiple robots, AICO2).
* `flexiv_isaac/`: the package the examples import. Its `pick_place` and `stacking` tasks don't work yet.
* `tools/`: connection check, RDK scripts, calibrated USD export (has its own README).
* `assets/`: the Flexiv Sim Assets submodule, pinned to a release. **Never edit it.** A model fix goes to that repo; here, only move the pin.

## Things that look like bugs but are not

* **Never connects, no error:** Elements Studio is not on the *External* physics engine, a VPN or firewall blocks multicast, or a container is off the host network. The plugin finds Elements Studio by multicast.
* **"Version of this client is incompatible with robot":** the `flexivrdk` release is not for this Elements Studio.
* **Nominal kinematics after connecting:** Remote Mode was off, or the model has no calibration support.
* **An AICO2 arm does not move:** it is two robots, each with its own Elements Studio; the auxiliary robot needs the `dualRobotCommCfg.xml` settings in the README, and both must be started.
* **Joint count error:** the configuration file's USD is not the simulated robot's model. Joint values carry no names, so their order comes from the USD and is printed at startup.

## Changing code

* Flexiv MuJoCo (`flexivrobotics/flexiv_sim_mujoco`) is this repo's counterpart, with the same bridge app, configuration files, tools and version numbers. A change to shared behaviour belongs in both; say so in the pull request if it is made in one only.
* `setup_ws.sh` pins the `flexivsimplugin` and `flexivrdk` release lines to this branch's Elements Studio. Change them only with the README's compatibility table.
* Keep the README in step with any change to a command, flag or configuration key.
* The only automated test, of `flexiv_isaac/calibration.py`, runs in CI and needs no Isaac Sim: `pip install usd-core numpy pyyaml`, then `python run_ci_verification.py` in `tools/calibration/test/`. Everything else needs Isaac Sim, and the bridge app also a person with Elements Studio: say which commands above you ran.
* Branches: `feature/<name>` or `fix/<name>`, from the line's `vX.x` branch. Never commit a real robot serial number.
