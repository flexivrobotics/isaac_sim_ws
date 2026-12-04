# Flexiv Isaac Sim

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)


## Overview

Flexiv Isaac Sim connects **NVIDIA Isaac Sim** to **Flexiv Elements Studio** through [Flexiv Sim Plugin](https://github.com/flexivrobotics/flexiv_sim_plugin). It demonstrates how to use the Flexiv Sim Plugin API alongside the Nvidia Isaac Sim API to relay robot control commands and physics state between Elements Studio and Isaac Sim, so that simulated Flexiv robots are driven by the same force-torque controller used on real robots and can be programmed with the Flexiv RDK.

```
┌─────────────────────────────────────────┐
│       User Program with RDK Client      │
│          (send robot commands)          │
└───────────────────┬─────────────────────┘
                    │ RDK API
                    ▼
┌─────────────────────────────────────────┐
│         Flexiv Elements Studio          │
│   (simulated controller + RDK Server)   │
└───────────────────┬─────────────────────┘
                    │ Flexiv Sim Plugin API
                    ▼
┌─────────────────────────────────────────┐
│            Flexiv Isaac Sim             │
│ (Flexiv Sim Plugin API + Isaac Sim API) │
└───────────────────┬─────────────────────┘
                    │ Isaac Sim API
                    ▼
┌─────────────────────────────────────────┐
│           NVIDIA Isaac Sim              │
│           (physics engine)              │
└─────────────────────────────────────────┘
```


## Environment Compatibility

| **OS**                | **Platform** | **NVIDIA Isaac Sim** | **Python interpreter** |
| --------------------- | ------------ | -------------------- | ---------------------- |
| Linux (Ubuntu 22.04+) | x86_64       | v6.x                 | 3.12, Isaac Sim's own  |

Isaac Sim runs natively or in its container, see [Setup](#setup), on a computer that meets NVIDIA's [system requirements](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html).

Each release of Flexiv Isaac Sim works with specific versions of Flexiv Elements Studio, Flexiv Sim Plugin, Flexiv RDK and Flexiv Sim Assets, listed in the COMPATIBILITY section of its [release notes](https://github.com/flexivrobotics/isaac_sim_ws/releases). The [Flexiv SDK compatibility](https://flexivrobotics.github.io/flexiv_sdk_compatibility/) page lists the Elements Studio versions of each Flexiv Sim Plugin and Flexiv RDK release, to help pick versions that work together.

This `v2.x` branch is the release line for Elements Studio v3E.x, which simulates the Enlight and MICO series. Its latest release is for Elements Studio v3E.2. For Elements Studio v3E.1, check out the release for it: `git checkout v2.1.0`. For Elements Studio v3.11.x, which simulates the Rizon and AICO series, use the `v1.x` branch. For an earlier release, check out its release tag, e.g. `git checkout v1.5.0`.

Elements Studio v3E.2 simulates every robot in this repo: the Enlight L, the Enlight LL, and the MICO Core, Plus and Ultra. A MICO has to start at the home pose of Elements Studio v3E.2's controller, which `examples/mico_app_config.yaml` sets with `initial_q`.


## Demos

### 1. Tower of Hanoi

[![Rizon 4 Masters the Tower of Hanoi Game in Isaac Sim with the Flexiv-Isaac Bridge App](https://img.youtube.com/vi/jZT6Ei0L3gk/0.jpg)](https://www.youtube.com/watch?v=jZT6Ei0L3gk)

### 2. Peg-in-hole

https://github.com/user-attachments/assets/e575bf70-9ffb-47a5-8aec-4cda8d25c08e

### 3. Single robot polish

https://github.com/user-attachments/assets/a0c39e70-4469-4405-a07d-e0d8a0ad589b

### 4. Dual robot polish

https://github.com/user-attachments/assets/7462a9bd-3cfd-40cc-95f7-b4fda0a74f30


## Pre-requisites

Before using Flexiv Isaac Sim, install Flexiv Elements Studio v3E.2 and
create a simulated robot by following
[Flexiv Elements Studio Setup](https://github.com/flexivrobotics/flexiv_sim_plugin/blob/v2.2.0/docs/elements_studio_setup.md).

Elements Studio runs on Ubuntu 22.04 only. On a newer Ubuntu, run it in a container instead of installing it, see [Run Elements Studio in a container](#run-elements-studio-in-a-container).

### Run Elements Studio in a container

`launch_elements_studio.sh` runs Elements Studio from its release package, unchanged, in an Ubuntu 22.04 container. It needs Docker Engine and a local display.

1. Extract the Elements Studio package, e.g. to `~/FlexivElementsStudio`. Don't run its `setup_FlexivElements.sh`: the container image already has what it installs.
2. Select the external physics engine, once per package, so that Isaac Sim can connect:

       cd ~/FlexivElementsStudio && bash switch_physics_engine.sh

   Select *External* when prompted.
3. From this repo, start Elements Studio:

       bash launch_elements_studio.sh ~/FlexivElementsStudio

   The first launch builds the image, which takes a few minutes. Then the Elements Studio window opens; create a simulated robot in it as the setup guide describes.

The container runs as your user and keeps everything in the package folder, so the simulated robots you create persist. It shares this computer's network, so the Flexiv-Isaac Bridge App, RDK and DDK reach the simulated robot just as with a native install. For the same reason, only one Elements Studio can run on a computer at a time. To open a shell in the container instead, e.g. to debug, run `bash launch_elements_studio.sh ~/FlexivElementsStudio shell`; run `bash launch_elements_studio.sh -h` for all options.


## Setup

The setup installs the `flexivsimplugin` Python package into Isaac Sim's bundled Python. That plugin is the middleware connecting the Flexiv-Isaac Bridge App to Elements Studio. Everything else runs straight from this repo, so nothing is copied into Isaac Sim:

| **Folder**      | **Contents**                                                      |
| --------------- | ----------------------------------------------------------------- |
| `assets/`       | [Flexiv Sim Assets](https://github.com/flexivrobotics/flexiv_sim_assets), a git submodule: the USD of every Flexiv robot and gripper in `assets/usd/`, and their kinematics templates for calibration |
| `examples/`     | The Flexiv-Isaac Bridge App, its configuration files, the follow-target example, and in `examples/assets/` the example environments |
| `flexiv_isaac/` | The Python package the examples import: robot, calibration, controllers and tasks. The `pick_place` and `stacking` tasks don't work yet. |
| `tools/`        | Connection check, RDK, and a calibrated USD export the bridge app does not need |

Clone this repo with its submodule, the robot models:

    git clone --recurse-submodules https://github.com/flexivrobotics/isaac_sim_ws.git

In a clone made without `--recurse-submodules`, `setup_ws.sh` (natively) or `launch_isaac_sim.sh` (for the container) fetches them, or run `git submodule update --init`. The submodule is pinned to the Flexiv Sim Assets release this repo is tested with; to try another release, point a robot's `usd` in the configuration file at a checkout of it.

Flexiv Isaac Sim runs against either a natively installed Isaac Sim or the Isaac Sim container. Where later sections say `<isaac_sim_root_dir>`, they mean wherever Isaac Sim lives: `~/isaacsim` (or your install path) for Option A, and `/isaac-sim` inside the container for Option B. Run the commands in later sections from the root of this repo, which is `/workspace` inside the container.

### Option A: native Isaac Sim

1. Install NVIDIA [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/index.html).
2. Note down Isaac Sim's installation directory, e.g. `~/isaacsim`.
3. From this repo, run the setup:

       bash setup_ws.sh ~/isaacsim

### Option B: Isaac Sim container

1. Follow NVIDIA's [container installation guide](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_container.html) to set up the NGC prerequisites (an NGC account and `docker login`). The image itself is pulled automatically on first launch.

2. From this repo, launch a shell in the container:

       bash launch_isaac_sim.sh shell

   This mounts this repo at `/workspace` inside the container, along with the persistent cache directories, and sets the options Isaac Sim needs. The mount is read-only, so edit the configuration files in this repo on the host; the container sees each change straight away. When a local display is available, the shell forwards it, so the bridge app and the examples open their Isaac Sim window. The script's other modes, `native` and `webrtc`, start the plain Isaac Sim app straight away, without a shell to run the setup in; run `bash launch_isaac_sim.sh -h` for all options.

3. Inside the container, run the setup. The shell starts in `/workspace`:

       bash setup_ws.sh

   Isaac Sim is auto-detected at `/isaac-sim`.

   The container runs with `--rm`, so everything installed inside it is discarded on exit. Re-run this step after each launch; it takes seconds once the wheel is cached.

> The container runs on the host network, because the plugin discovers Elements Studio over Zenoh multicast scouting, which does not cross Docker's default bridge network. On the default network the Bridge App starts normally but never connects.

If you used an earlier release of this repo, its files installed into Isaac Sim are no longer used, and the Python package `isaacsim.robot.manipulators.examples.flexiv` is now `flexiv_isaac`.

The setup installs the newest 2.2.x release of `flexivsimplugin`, the release line this release supports, so re-running it picks up plugin bug fixes. To install a specific version instead, pass it with `--plugin-version`, e.g. `--plugin-version 2.2.0`.

Flexiv RDK only connects to the Elements Studio version it was released for. The setup installs the newest 2.2.x release, which is for Elements Studio v3E.2. To install a specific version instead, pass it with `--rdk-version`. With the wrong release, RDK fails with "Version of this client is incompatible with robot", and the Bridge App keeps the robot's nominal kinematics.

## Verify setup

To verify that the setup is successful, run the example Python application:

    <isaac_sim_root_dir>/python.sh examples/follow_target_with_rmpflow.py

WARNING: When running Isaac Sim for the first time, it takes a couple of minutes to warm up the shader cache. You will notice that the CPU is fully loaded and the Isaac Sim window seems frozen. Please wait patiently and do not force quit the program.

After the example program is up and running, select the `TargetCube` prim under `World` from the Stage view, then drag it around, the robot TCP should follow the cube. The flange keeps pointing down, so it follows wherever it can reach with that orientation, mostly in front of the robot.


### Run Flexiv-Isaac Bridge App

1. Edit the configuration file `examples/single_arm_app_config.yaml` according to the instructions in it.
   Optionally, with the simulated robot started in Elements Studio, check that Isaac Sim can reach it before starting the app:

       <isaac_sim_root_dir>/python.sh tools/check_sim_plugin_connection.py "Enlight L-123456"

   It reports for each serial number whether the plugin finds the robot, and what to check if not.
2. Start Flexiv-Isaac Bridge App using configurations in `single_arm_app_config.yaml`:

       <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/single_arm_app_config.yaml

3. The app will launch an Isaac Sim window and start the physics loop (i.e. *Play*) automatically.
4. Go back to Elements Studio. Go to *Settings* → *Remote Mode*, then enable Remote Mode and select *Ethernet* from the drop-down list; the app needs it to pull the robot's calibration through RDK, see [Robot calibration](#robot-calibration). Then restart the exited simulator by toggle on the *Connect* button.
5. Wait for the connection to establish. If the connection is successful, you should see in Elements Studio a robot at home pose with no error. The app then calibrates the robot, see below, and logs `Calibrated robot [...]`.

### Robot calibration

Each robot's kinematics are calibrated per unit, e.g. where an Enlight LL's two arms are mounted. The bundled USDs carry a model's nominal kinematics, so the app calibrates each robot in Isaac Sim once it connects, in three steps:

1. It connects to the robot in Elements Studio with the nominal kinematics of the USD. The robot's RDK server is only reachable while it is connected.
2. It pulls the robot's calibrated kinematics through [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), which `setup_ws.sh` installs, while the physics loop keeps running. RDK needs Remote Mode (*Ethernet*) on in Elements Studio.
3. It applies them to that robot in Isaac Sim, then resets the simulation for about a quarter of a second, keeping every robot's joint positions.

Nothing is written to disk, so the calibration is pulled again each time the app starts. The kinematics template RDK fills in is the robot's `kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout its USD comes from, `assets/` by default, so no internet access is needed. If the calibration cannot be pulled, e.g. because Remote Mode is off, the app logs a warning and the robot keeps the nominal kinematics. Calibration is supported for the Rizon series, Enlight L and Enlight LL; other models log a warning and keep the nominal kinematics.

To use a calibrated USD outside this app, e.g. in your own Isaac Sim scenes, export one with [tools/calibration/export_calibrated_usd.py](tools/calibration/README.md).

### Verify everything is working

Drive the robot through RDK, with Remote Mode still on. [tools/rdk/joint_swing.py](tools/rdk/joint_swing.py) swings every joint of every arm of the robot around its home pose. Run it with Isaac Sim's Python, which `setup_ws.sh` installed RDK into, and check that the robot in Isaac Sim swings with it:

    <isaac_sim_root_dir>/python.sh tools/rdk/joint_swing.py "Enlight L-123456" --amplitude 6 --cycles 3

To check force control, [tools/rdk/contact_force_check.py](tools/rdk/contact_force_check.py) presses the flange of the robot's first arm on the ground with 10 N, and checks the contact force Elements Studio measures. Run it on a robot without tools:

    <isaac_sim_root_dir>/python.sh tools/rdk/contact_force_check.py "Enlight L-123456"

A MICO Plus's flange can't reach the ground, so it presses on a table instead. Start the app with `env_usd: "examples/assets/mico_plus_table_env.usda"` in `mico_app_config.yaml`, which adds the table below the left flange, and give the check the table's height:

    <isaac_sim_root_dir>/python.sh tools/rdk/contact_force_check.py "MICO Plus-123456" --surface-z 0.312

In Remote Mode, Elements Studio's jogging and free-drive controls are disabled, so drive the robot through RDK, see [Control the simulated robot(s) programmatically](#control-the-simulated-robots-programmatically).

## After the first run

To restart the whole setup after the first run:

1. Start the Flexiv-Isaac Bridge app first.
2. Then start the simulated robot in Elements Studio.

If you have made some changes and need to restart the Isaac Sim app:

1. Close Flexiv-Isaac Bridge app.
2. In Elements Studio, click *CHANGE CONNECTION*, then toggle off the *Connect* button to close the simulated robot. You do not need to exit the whole Elements Studio program.
3. Restart Flexiv-Isaac Bridge app.
4. Toggle on the *Connect* button to restart the simulated robot.

Alternatively, you can leave the simulated robot running and just restart the Isaac Sim app. The simulated robot in Elements Studio will sync with Isaac Sim after the app is restarted. However, soft error might occur and you can just clear them from Elements Studio and continue to normal operations.

## Dual-arm robots (MICO, Enlight LL)

A dual-arm robot, such as Enlight LL, MICO Core, MICO Plus or MICO Ultra, is **one** robot: one serial number and one controller drive both arms and any waist joints (external robot axes). So it is a single robot block in the configuration file, not two, and it needs only one Elements Studio.

1. Edit the configuration file `examples/mico_app_config.yaml`: set `serial_number` to the simulated robot you created in Elements Studio, and `usd` to the USD of the same model.
   Keep its `initial_q`: Elements Studio v3E.2's controller starts a MICO at that home pose, not at the one authored in the USD, and stops when the robot starts elsewhere. For a MICO Core, which has no waist, leave out the first two values.
   For an Enlight LL, use `enlight_ll_app_config.yaml` instead. Where its two arms are mounted is part of the robot's calibration, so the bundled `enlight_ll` USD has both arms at the origin, overlapping, until the app [calibrates the robot](#robot-calibration) once it connects.
2. Start Flexiv-Isaac Bridge App using configurations in `mico_app_config.yaml` (or `enlight_ll_app_config.yaml`):

       <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/mico_app_config.yaml

The robot states and commands carry joint values without joint names, so the app sends and applies them in the order the controller uses, which it derives from the USD the same way the controller derives it from the URDF; the order is printed at startup, and `initial_q` uses the same order. If the controller's robot model has a different number of joints than the USD, the app logs an error and ignores the commands. Each arm can carry its own gripper, mounted on `left_arm_flange` or `right_arm_flange` and driven by its own pair of digital outputs (`DOUT[0]` / `DOUT[1]` open / close the first gripper, `DOUT[2]` / `DOUT[3]` the second, by default).

## Multi-robot support

This framework supports simulating and controlling multiple robots, each with its own Elements Studio. (`multi_robot_app_config.yaml` sets up two single-arm robots; for one robot with two arms, see [Dual-arm robots](#dual-arm-robots-mico-enlight-ll).)

1. Add multiple robots in the configuration file `examples/multi_robot_app_config.yaml`.
2. Start Flexiv-Isaac Bridge App using the updated configurations in `multi_robot_app_config.yaml`:

       <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/multi_robot_app_config.yaml

3. Find a second Ubuntu 22.04 computer, connect it to the first computer via Ethernet cable. Then on the first computer, check that this wired Ethernet connection is visible in the network settings, then change the IPv4 setting of this wired connection to "Shared to other computers". Alternatively, connect both computers to the same network router via **wired** connection.
4. Make sure both computers are able to ping each other.
5. Install Flexiv Elements Studio on the **second** computer, then create a new simulated robot. Now each computer has a robot controller with Elements Studio.
6. Start the first simulated robot on the first computer, then wait for connection with Isaac Sim. You should see one of the robots in Isaac Sim moves a little bit when the connection is established.
7. Start the second simulated robot on the second computer, then wait for connection with Isaac Sim. You should see the other robot in Isaac Sim moves a little bit when the connection is established.
8. Execute test projects from both Elements Studios and check that both robots are working in Isaac Sim.

## Collect data from the simulated robot(s)

You can collect data from the simulated robot(s) using [Flexiv DDK](https://github.com/flexivrobotics/flexiv_ddk) (Data Distribution Kit) at up to 1kHz frequency:

1. Set up Flexiv DDK according to the instructions found in the repo.
2. Start Isaac Sim and Elements Studio.
3. Run DDK programs to collect data from one or more simulated robots.

Note: the DDK program doesn't have to run on the same computer as the Elements Studio, it can be any computer that's under the same local network as the Elements Studio computer.

## Control the simulated robot(s) programmatically

Besides using the drag-and-drop graphical interface in Elements Studio to create projects to control the simulated robot(s), you can also control them programmatically using [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk) (Robotic Development Kit) in a real-time or non-real-time manner:

1. `setup_ws.sh` installs RDK into Isaac Sim's Python. To run RDK programs with another Python, set up Flexiv RDK according to the instructions found in the repo.
2. Start Isaac Sim and Elements Studio, with Remote Mode on, as in [Run Flexiv-Isaac Bridge App](#run-flexiv-isaac-bridge-app).
3. Run RDK programs to control one or more simulated robots.

   For example, [tools/rdk/joint_swing.py](tools/rdk/joint_swing.py) swings every joint of every arm of a robot around its home pose, so you can see both arms of a dual-arm robot move in Isaac Sim:

       <isaac_sim_root_dir>/python.sh tools/rdk/joint_swing.py "Enlight LL-123456" --amplitude 6 --cycles 3

Note: the RDK program doesn't have to run on the same computer as the Elements Studio, it can be any computer that's under the same local network as the Elements Studio computer.
