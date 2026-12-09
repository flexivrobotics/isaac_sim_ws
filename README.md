# Flexiv Isaac Sim

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)

Flexiv Isaac Sim connects **NVIDIA Isaac Sim** to **Flexiv Elements Studio** through [Flexiv Sim Plugin](https://github.com/flexivrobotics/flexiv_sim_plugin), so simulated Flexiv robots are driven by the same force-torque controller as real ones, and programmed with Flexiv RDK. It also shows how to use the Flexiv Sim Plugin API alongside the Isaac Sim API.

```
RDK program
   │ RDK API
   ▼
Elements Studio      simulated controller, RDK server
   │ Sim Plugin API
   ▼
Flexiv Isaac Sim     this repo: the bridge app
   │ Isaac Sim API
   ▼
NVIDIA Isaac Sim     physics
```

## Compatibility

| **OS**                | **Platform** | **NVIDIA Isaac Sim** | **Python interpreter** |
| --------------------- | ------------ | -------------------- | ---------------------- |
| Linux (Ubuntu 22.04+) | x86_64       | v6.x                 | 3.12, Isaac Sim's own  |

Isaac Sim runs natively or in its container, on a computer that meets NVIDIA's [system requirements](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html).

Pick the release for your Elements Studio:

| **Elements Studio** | **Robots**                                              | **Flexiv Isaac Sim**  |
| ------------------- | ------------------------------------------------------- | --------------------- |
| v3.11.x             | Rizon and AICO series                                   | this `v1.x` branch    |
| v3E.2               | Enlight L, Enlight LL, MICO Core, MICO Plus, MICO Ultra | the `v2.x` branch     |
| v3E.1               | Enlight L                                               | `git checkout v2.1.0` |

For an earlier release, check out its tag, e.g. `git checkout v1.4.0`.

The COMPATIBILITY section of each [release's notes](https://github.com/flexivrobotics/isaac_sim_ws/releases) lists the Elements Studio, Flexiv Sim Plugin, Flexiv RDK and Flexiv Sim Assets versions it works with. The [Flexiv SDK compatibility](https://flexivrobotics.github.io/flexiv_sdk_compatibility/) page lists them for every plugin and RDK release.

## Demos

Tower of Hanoi, with a Rizon 4:

[![Tower of Hanoi](https://img.youtube.com/vi/jZT6Ei0L3gk/0.jpg)](https://www.youtube.com/watch?v=jZT6Ei0L3gk)

Peg-in-hole:

https://github.com/user-attachments/assets/e575bf70-9ffb-47a5-8aec-4cda8d25c08e

More: [single robot polish](https://github.com/user-attachments/assets/a0c39e70-4469-4405-a07d-e0d8a0ad589b), [dual robot polish](https://github.com/user-attachments/assets/7462a9bd-3cfd-40cc-95f7-b4fda0a74f30).

## Prerequisites

Install Flexiv Elements Studio v3.11.x and create a simulated robot, following [Flexiv Elements Studio Setup](https://github.com/flexivrobotics/flexiv_sim_plugin/blob/v1.x/docs/elements_studio_setup.md). Elements Studio runs on Ubuntu 22.04 only; on a newer Ubuntu, run it in a container.

### Run Elements Studio in a container

`launch_elements_studio.sh` runs an unchanged Elements Studio release package in an Ubuntu 22.04 container. It needs Docker Engine and a local display.

1. Extract the package, e.g. to `~/FlexivElementsStudio`. Don't run its `setup_FlexivElements.sh`; the image already has what it installs.
2. Select the external physics engine, once per package: run `cd ~/FlexivElementsStudio && bash switch_physics_engine.sh`, and pick *External*.
3. From this repo, run `bash launch_elements_studio.sh ~/FlexivElementsStudio`. The first launch builds the image, in a few minutes.

The simulated robots you create persist in the package folder. The container shares this computer's network, so only one Elements Studio runs per computer. Run `bash launch_elements_studio.sh -h` for its other options, such as a shell.

## Setup

The setup installs the `flexivsimplugin` and `flexivrdk` Python packages into Isaac Sim's Python. Everything else runs from this repo. Clone it with its submodule, the robot models:

    git clone --recurse-submodules https://github.com/flexivrobotics/isaac_sim_ws.git

In a clone without the submodule, `setup_ws.sh` fetches it, or `launch_isaac_sim.sh` for the container.

### Option A: native Isaac Sim

1. Install NVIDIA [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/index.html), e.g. to `~/isaacsim`.
2. From this repo, run `bash setup_ws.sh ~/isaacsim`.

### Option B: Isaac Sim container

1. Set up NGC access (an NGC account and `docker login`) as NVIDIA's [container installation guide](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/install_container.html) describes. The image is pulled on first launch.
2. From this repo, run `bash launch_isaac_sim.sh shell`. It mounts this repo read-only at `/workspace`, so edit the configuration files on the host, and forwards the display. Run it with `-h` for its other modes.
3. In the container, run `bash setup_ws.sh`. The container is discarded on exit, so run it after each launch; it takes seconds once the wheel is cached.

The commands below run from the root of this repo, with `<isaac_sim_root_dir>` standing for `~/isaacsim` (Option A) or `/isaac-sim` (Option B).

The setup installs the newest 1.3.x `flexivsimplugin`, 1.3.1 or later, and 1.9.x `flexivrdk`, so re-running it picks up their bug fixes. RDK 1.9.4.1 is for Elements Studio v3.11.3 and v3.11.4; for v3.11.2, run the setup with `--rdk-version 1.9.3`. Pin a plugin version with `--plugin-version`; run `bash setup_ws.sh -h` for all options.

## Quick start

1. **Check the setup.** Run the follow-target example, which needs no Elements Studio:

       <isaac_sim_root_dir>/python.sh examples/follow_target_with_rmpflow.py

   The first start warms up the shader cache for a few minutes, with the window frozen: don't force quit. Then select `World/TargetCube` in the Stage view and drag it: the flange follows it, pointing down, wherever it can reach.
2. **Configure the robot.** Set the serial number of your simulated robot in `examples/single_arm_app_config.yaml`. Optionally, before starting the bridge app, toggle on *Connect* in Elements Studio and check that Isaac Sim reaches the robot: `<isaac_sim_root_dir>/python.sh tools/check_sim_plugin_connection.py "Rizon 4-123456"`.
3. **Start the bridge app.** It opens Isaac Sim and presses *Play*:

       <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/single_arm_app_config.yaml

4. **Connect Elements Studio.** In *Settings* → *Remote Mode*, enable Remote Mode with *Ethernet*, which [calibration](#robot-calibration) needs, then toggle on *Connect*, or off and on again if it is still on from the check. The robot appears at its home pose with no error, and the app logs `Calibrated robot [...]`.
5. **Move the robot.** Swing every joint through RDK, and watch the robot in Isaac Sim follow:

       <isaac_sim_root_dir>/python.sh tools/rdk/joint_swing.py "Rizon 4-123456" --amplitude 6 --cycles 3

   [tools/rdk/contact_force_check.py](tools/rdk/contact_force_check.py) presses the flange of a robot without a tool onto the ground with a target force, and checks the force Elements Studio measures:

       <isaac_sim_root_dir>/python.sh tools/rdk/contact_force_check.py "Rizon 4-123456" --force 10

To restart, start the bridge app before the robot. To restart only the bridge app, close it, toggle off *Connect* in Elements Studio (under *CHANGE CONNECTION*), start the app, and toggle *Connect* back on. You can also restart the app with the robot left connected: the robot syncs with it, but may raise soft errors to clear in Elements Studio.

## Robot calibration

Each robot unit has its own calibrated kinematics, with joint origins slightly off the model's, while the USDs carry the model's nominal ones. A robot connects with the nominal kinematics first, as its RDK server is only reachable once connected. Then the app pulls its calibration through [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), applies it, and resets the simulation for about a quarter of a second, keeping the joint positions. RDK fills in the robot's kinematics template, `kinematics/<robot>.yaml` in the Flexiv Sim Assets checkout its USD comes from (`assets/` by default), so no internet access is needed. Nothing is written to disk: the app pulls the calibration on every start.

Calibration needs Remote Mode on, and supports the 7-DoF Rizon series. Otherwise the app logs a warning and keeps the nominal kinematics. To use a calibrated USD in your own scenes, export one with [tools/calibration/export_calibrated_usd.py](tools/calibration/README.md).

## Multiple robots

Each robot needs its own Elements Studio, so its own computer. `examples/multi_robot_app_config.yaml` sets up two robots.

1. Connect a second computer to this one by a **wired** link, either directly with IPv4 set to "Shared to other computers", or through one router. Check that each pings the other.
2. Install Elements Studio on the second computer and create a simulated robot there.
3. Set each robot's `serial_number` in `multi_robot_app_config.yaml`, start the bridge app with it, then start each robot. Each one moves slightly in Isaac Sim when it connects.

## AICO2

Elements Studio v3.11.x simulates an AICO2 as a real one runs: two robots on one torso, one per arm, each with its own controller and Elements Studio. The main robot, on the left arm adapter, drives the torso; the auxiliary robot, on the right, reads the torso from the main robot's controller. In Isaac Sim, the AICO2 is one robot driven by both.

| AICO2    | Main robot | Auxiliary robot | External axis (e.g.) |
| -------- | ---------- | --------------- | -------------------- |
| AICO2-4  | Rizon 4    | Rizon 4R        | AICO2-4-D3           |
| AICO2-10 | Rizon 10   | Rizon 10R       | AICO2-10-D2          |

1. Set up two computers with Elements Studio, as for [multiple robots](#multiple-robots).
2. In the first Elements Studio, create the main robot, and enable the AICO2's external axis in *Settings* → *External Axis*. Elements Studio adds the torso to its model.
3. In the second, create the auxiliary robot with no external axis. With the simulation closed, edit `user_data_ui/simDir/<simulation>/user_data/settings/dualRobotCommCfg.xml` in its Elements Studio folder: set `enable` to `1`, `robot_role` to `2`, `ip_address` to `tcp://<main robot's computer's IP address>:17009`, and `external_axis_param_cfg_file` to the main robot's, e.g. `AICO2-4-D3.xml`.
4. Set both `serial_number`s in [examples/aico2_app_config.yaml](examples/aico2_app_config.yaml), which sets up an AICO2-4; for an AICO2-10, set `usd` to `assets/usd/aico2_10/aico2_10.usda`. Start the bridge app with it:

       <isaac_sim_root_dir>/python.sh examples/flexiv_isaac_bridge_app.py --config examples/aico2_app_config.yaml

5. Start both simulations, with Remote Mode (*Ethernet*) on in both. Then move both arms together between their home and zero poses:

       <isaac_sim_root_dir>/python.sh tools/rdk/home_zero_motion.py "Rizon 4-123456" "Rizon 4R-654321" --cycles 2

The app keeps the AICO2's nominal kinematics: it doesn't calibrate a robot driven by several controllers.

## Joint motors with Elements Studio

Elements Studio simulates the motor of each Flexiv joint itself, and sends the torque of the spring and damper between that motor and the link. So for the joints it drives by torque, the app changes two things, and prints these joints at startup:

- **Armature.** Each joint of a Flexiv Sim Assets model has an armature, the inertia of its motor reflected through the gear, which is the right physics when your own code drives the robot. Elements Studio simulates that inertia, so the app sets the armature of these joints to 0, and the motor's inertia is counted once.
- **Damper.** Elements Studio computes each torque from the joint's state at the start of the physics step. The app applies the damper part of it implicitly, at the end of the step, through each joint's drive, which ensures stability on the light wrist links. At rest and in steady motion the robot gets exactly the torque Elements Studio sends.

A joint Elements Studio drives by velocity, like an AICO2's torso (`velocity_joints`), is left as it is: Elements Studio simulates no motor for it. To leave any other joint as it is, list it in the robot's `keep_armature_joints`, e.g. `keep_armature_joints: ["joint7"]`.

## Control and record the robots

Besides running projects in Elements Studio, you can reach the simulated robots from any computer on the same network:

* Drive them with [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk), in real time or not, with Remote Mode on. The setup installs it into Isaac Sim's Python; [tools/rdk/](tools/rdk/) has examples.
* Record them with [Flexiv DDK](https://github.com/flexivrobotics/flexiv_ddk), at up to 1 kHz.

In Remote Mode, Elements Studio's jogging and free-drive controls are disabled.

## Troubleshooting

| **Symptom**                                                | **Cause and fix**                                                                                                                                                                                                                                                                  |
| ---------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| The bridge app starts but never connects                   | The serial number does not match, *Connect* is off in Elements Studio, Elements Studio is not on the *External* physics engine, Isaac Sim runs in a container off the host network, or a VPN blocks multicast. `tools/check_sim_plugin_connection.py <serial>` says what to check. |
| RDK: "Version of this client is incompatible with robot"   | The RDK release is not for this Elements Studio. Re-run the setup with the right `--rdk-version`.                                                                                                                                                                                  |
| The robot keeps its nominal kinematics                     | Remote Mode was off when it connected, or its model has no calibration support.                                                                                                                                                                                                    |
| The app logs a joint count error and ignores commands      | The USD in the configuration file is not the model of the simulated robot.                                                                                                                                                                                                         |
| An AICO2 arm does not move                                 | Start both robots, and give the auxiliary one the `dualRobotCommCfg.xml` settings of [AICO2](#aico2).                                                                                                                                                                              |
| Soft errors after restarting the bridge app                | The robot stayed connected. Clear them in Elements Studio, or toggle off *Connect* before restarting.                                                                                                                                                                              |
| `isaacsim.robot.manipulators.examples.flexiv` is not found | Earlier releases installed it into Isaac Sim; it is now `flexiv_isaac`, in this repo.                                                                                                                                                                                              |

## Repository layout

| **Folder**      | **Contents**                                                                                                                                  |
| --------------- | --------------------------------------------------------------------------------------------------------------------------------------------- |
| `assets/`       | [Flexiv Sim Assets](https://github.com/flexivrobotics/flexiv_sim_assets), a submodule: robot and gripper USDs in `usd/`, kinematics templates |
| `examples/`     | The Flexiv-Isaac Bridge App, its configuration files, the follow-target example and its environments                                          |
| `flexiv_isaac/` | The Python package the examples import. Its `pick_place` and `stacking` tasks don't work yet.                                                 |
| `tools/`        | Connection check, RDK examples, calibrated USD export                                                                                         |

The submodule is pinned to the Flexiv Sim Assets release this repo is tested with. To try another, point a robot's `usd` in the configuration file at a checkout of it.
