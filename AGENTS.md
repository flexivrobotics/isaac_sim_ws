# AGENTS.md

Instructions for coding agents in Flexiv Isaac Sim. What the repo is and how a person uses it: [README.md](README.md). This file holds only what an agent needs on top of it.

## Helping someone use this repo

Before changing anything, ask for what the README cannot know:

* their Elements Studio version, which picks the branch or release (see the README's compatibility table) and the `flexivsimplugin` and `flexivrdk` versions;
* the serial number and model of each simulated robot, e.g. `Enlight L-123456`, which go into the configuration file;
* whether Isaac Sim is installed natively (where) or runs in its container.

Then follow the README's quick start, and check each step before the next. Run `tools/check_sim_plugin_connection.py <serial>` while the robot is connected in Elements Studio and the bridge app is not running, and `tools/rdk/joint_swing.py <serial>` once the bridge app has connected. The person has to click in Elements Studio (*External* physics engine, Remote Mode, *Connect*); say exactly what to click, and wait for them.

When something fails, start from the README's troubleshooting table. The bridge app waits for a connection without logging why it does not come; the connection check says why.

## Commands

    bash setup_ws.sh <isaac_sim_root_dir>          # native; in the container: bash setup_ws.sh
    bash launch_elements_studio.sh <package_dir>   # Elements Studio in a container
    bash launch_isaac_sim.sh shell                 # Isaac Sim container, repo at /workspace (read-only)
    <isaac_sim_root_dir>/python.sh examples/follow_target_with_rmpflow.py   # needs no Elements Studio
    <isaac_sim_root_dir>/python.sh tools/check_sim_plugin_connection.py "<serial>"
    <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/<config>.yaml
    <isaac_sim_root_dir>/python.sh tools/rdk/joint_swing.py "<serial>"

The shell scripts, the bridge app and the tools take `-h`. The first Isaac Sim start compiles shaders for several minutes with the window frozen; don't kill it.

## Changing code

* `assets/` is the Flexiv Sim Assets submodule, pinned to a release. **Never edit it.** A model fix goes to that repo; here, only move the pin.
* `COMPATIBLE_SIM_PLUGIN_VER` and `COMPATIBLE_RDK_VER` in `examples/flexiv_isaac_bridge_app.py` pin the `flexivsimplugin` and `flexivrdk` release lines to this branch's Elements Studio, and `setup_ws.sh` installs from them. `COMPATIBLE_SIM_PLUGIN_VER` is the oldest plugin patch release the app works with, e.g. 2.2.1, and its line the first two numbers. Change them only with the README's compatibility table.
* Keep the README and this file in step with any change to a command, flag or configuration key.
* The automated tests are the ones `.github/workflows/` runs. They need no Isaac Sim: run them locally as the workflows do. Everything else needs Isaac Sim, and the bridge app also a person with Elements Studio: say which commands you ran.
* Branches: `feature/<name>` or `fix/<name>`, from the line's `vX.x` branch. Never commit a real robot serial number.
