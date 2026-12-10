# Copyright (c) 2021-2023, NVIDIA CORPORATION. All rights reserved.
#
# NVIDIA CORPORATION and its licensors retain all intellectual property
# and proprietary rights in and to this software, related documentation
# and any modifications thereto. Any use, reproduction, disclosure or
# distribution of this software and related documentation without an express
# license agreement from NVIDIA CORPORATION is strictly prohibited.
#

# App version
APP_VERSION = "1.5.1"

# Oldest compatible flexivsimplugin release, in the line of Elements Studio
# v3.11.x. Any later patch release in its line works too, e.g. 1.4.1, so plugin
# fixes need no new release of this app. 1.4.0 keeps each robot in step with
# Elements Studio after this app restarts.
COMPATIBLE_SIM_PLUGIN_VER = "1.4.0"

# Compatible flexivrdk release line, for pulling each robot's calibration: the
# one of Elements Studio v3.11.x
COMPATIBLE_RDK_VER = "1.9"

import os
import re
import sys
import yaml
import logging
import numpy as np
from typing import List, Dict, Optional
from enum import Enum
from argparse import ArgumentParser
from dataclasses import dataclass
from isaacsim import SimulationApp

# Root of this repo, which holds the flexiv_isaac package, the robot and gripper
# USDs in assets/ (the flexiv_sim_assets submodule) and the examples' scenes in
# examples/assets/.
REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, REPO_DIR)

# Middleware plugin for connecting to Flexiv Elements Studio
import flexivsimplugin


def release_numbers(version: str) -> List[int]:
    """The numbers a version starts with, e.g. [2, 2, 1, 1] for 2.2.1.1, or [2, 3, 0] for 2.3.0rc1."""
    return [int(n) for n in re.match(r"\d+(?:\.\d+)*", version).group().split(".")]


def is_compatible_plugin(version: str) -> bool:
    """Whether a flexivsimplugin version is COMPATIBLE_SIM_PLUGIN_VER or a later release in its line.

    Params:
        version: The version, e.g. 2.2.1, or 2.2.1.1 for a candidate on the PyPI test server.
    """
    found, oldest = release_numbers(version), release_numbers(COMPATIBLE_SIM_PLUGIN_VER)
    return found[:2] == oldest[:2] and found >= oldest


# Check version. A plugin outside COMPATIBLE_SIM_PLUGIN_VER is warned about
# rather than fatal so the app can run against in-development plugin builds.
# Tighten to a hard failure once the plugin version is stable.
if not is_compatible_plugin(flexivsimplugin.__version__):
    print(
        f"WARNING: this app needs flexivsimplugin {COMPATIBLE_SIM_PLUGIN_VER} or a later "
        f"{'.'.join(COMPATIBLE_SIM_PLUGIN_VER.split('.')[:2])}.x release, but found "
        f"{flexivsimplugin.__version__}. Continuing anyway; an older release can leave a robot "
        f"a step behind Elements Studio after this app restarts, and another line may not "
        f"match Elements Studio's messages.",
        file=sys.stderr,
    )


# Send this app's log messages to the console. Done here, before Isaac Sim
# starts, so it also covers the loggers used by the flexiv_isaac package.
logging.basicConfig(level=logging.INFO, format="[%(name)s] [%(levelname)s] %(message)s")


# Load config file
argparser = ArgumentParser()
argparser.add_argument("--config", required=True, help="Path to YAML config file")
args = argparser.parse_args()

# Start simulation main window
simulation_app = SimulationApp({"headless": False, "width": 1920, "height": 1080})

# Import isaac modules after SimulationApp is started
from isaacsim.core.api import World
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
from isaacsim.sensors.camera import Camera
from flexiv_isaac.calibration import apply_calibration_to_stage, chains_for_model, find_layers
from flexiv_isaac.kinematics_sync import KinematicsSync, robot_name_from_serial, template_path
from flexiv_isaac.flexiv_serial import (
    FlexivSerial,
    controller_joint_order,
    usd_home_joint_positions,
)
from isaacsim.robot.manipulators.grippers.parallel_gripper import ParallelGripper
from pxr import Usd, UsdPhysics, Sdf, Gf

# Physics and render loop period [sec]
RENDER_FREQ = 60.0
PHYSICS_FREQ = 2000.0

# Velocity loop gain [Nm*s/rad] of a joint the controller commands by velocity, like a servo drive
# in cyclic synchronous velocity mode, e.g. an external axis on Elements Studio v3.11.x. A drive's
# velocity loop is stiff: the external axis holds its pose under load within a fraction of a degree.
VELOCITY_DRIVE_DAMPING = 1.0e4

# Damper [Nm*s/rad] that the app applies implicitly to the joints whose motor and spring Elements
# Studio simulates, see FlexivSerial.apply_torques(): the damping of the joint spring Elements
# Studio simulates.
MOTOR_LINK_DAMPING = 2.0

# Number of digital output ports in a sim command (sim_plugin::kIOPorts, not exposed in Python)
SIM_PLUGIN_IO_PORTS = 16


# Gripper status
class GripperStatus(Enum):
    INIT = 0
    OPENED = 1
    CLOSED = 2


# Built-in gripper profiles, keyed by the tool's mount prim name (the `prim_name`
# in a robot's `tool` config block). A tool USD, a gripper of flexiv_sim_assets'
# usd/grippers/, is referenced onto the arm under `<robot_prim>/<prim_name>`, then
# a fixed joint mounts it to the arm flange. Each profile describes how to drive
# that gripper as an Isaac ParallelGripper:
#   ee            : end-effector prim, RELATIVE to the mount prim
#   mount_body    : the gripper's root link to fix to the flange, RELATIVE to the
#                   mount prim
#   joint         : the gripper's one driven joint; the fingers' joints mimic it
#   opened/closed : its positions for the open / closed states, in the units the
#                   articulation reports it. The Grav's finger_width_joint is the
#                   finger width [m], as a revolute joint, so in radians.
# Add a new gripper by adding an entry here for a gripper of flexiv_sim_assets.
GRIPPER_PROFILES = {
    "grav": {
        "ee": "Geometry/base_link/right_outer_bar/right_finger_mount/right_finger_tip",
        "mount_body": "Geometry/base_link",
        "joint": "finger_width_joint",
        "opened": 0.1,
        "closed": 0.0,
    },
}
# The schemas that make a gripper asset a robot of its own, removed from a gripper
# mounted on an arm, which becomes part of the arm's articulation
TOOL_ROOT_SCHEMAS = (
    "PhysicsArticulationRootAPI",
    "PhysxArticulationAPI",
    "NewtonArticulationRootAPI",
    "IsaacRobotAPI",
)


class BridgeRunner(object):
    """
    Set up world and run joint impedance control.

    Params:
        physics_dt (float): Physics loop period of the scene [sec].
        render_dt (float): Render loop period of the scene [sec].
        config (Dict): Configurations parsed from the config file.
        (Each robot's initial joint positions [rad] come from its `initial_q` config, else the
        home pose authored in its USD.)

    Each robot starts with the nominal kinematics of its USD, and is calibrated once it
    connects, in three steps:
      1. Connect to the robot in Elements Studio with the nominal kinematics. The robot's RDK
         server is only reachable while it is connected.
      2. Pull the robot's calibrated kinematics through RDK, in a child process, while the
         physics loop keeps running (KinematicsSync).
      3. Override the robot's link poses and joint anchors on the stage, and reset the world so
         the physics engine picks them up. Every robot keeps its joint positions.
    Nothing is written to disk. If the calibration cannot be pulled, a warning is logged and the
    robot keeps the nominal kinematics.
    """

    # Data struct for a gripper driven by two digital outputs of the robot
    @dataclass
    class GripperData:
        instance: ParallelGripper
        dout_open: int
        dout_close: int
        # The index of the robot's controller whose digital outputs drive it
        controller: int = 0
        status: GripperStatus = GripperStatus.INIT

    # Data struct for one controller, i.e. one simulated robot in Elements Studio, driving some or
    # all joints of a robot in Isaac Sim
    @dataclass
    class ControllerData:
        name: str
        serial_number: str
        sim_plugin: flexivsimplugin.UserNode
        # Its joints in its controller order, and their positions in the robot's joint list
        joints: List[str]
        positions: List[int]
        # The joints it drives, those no earlier controller of the robot drives, and their
        # positions in its own joint list. The others it only reads, e.g. the torso of an AICO2
        # for the auxiliary arm's controller.
        drives: List[str]
        drive_positions: List[int]
        # Of the joints it drives, those it commands by velocity [rad/s] instead of torque [Nm], and
        # their positions in its own joint list
        velocity_drives: List[str]
        velocity_positions: List[int]
        torque_drives: List[str]
        torque_positions: List[int]
        has_ft_sensor: bool
        last_connected: bool = False
        size_error_logged: bool = False
        # Calibration: the RDK sync while it runs, and whether it has been tried
        kinematics_sync: Optional[KinematicsSync] = None
        calibration_tried: bool = False

    # Data struct for a single robot
    @dataclass
    class SingleRobotData:
        name: str
        prim_path: str
        usd_path: str
        instance: FlexivSerial
        controllers: List["BridgeRunner.ControllerData"]
        grippers: List["BridgeRunner.GripperData"]
        initial_q: List[float]

    def __init__(
        self,
        physics_dt,
        render_dt,
        config: Dict,
    ) -> None:
        # Initialize logger
        self._logger = logging.getLogger("Flexiv-Isaac Bridge App")

        # fmt: off
        self._logger.info("——————————————————————————————————————————————————————————")
        self._logger.info(f"———            Flexiv-Isaac Bridge App v{APP_VERSION}            ———")
        self._logger.info("——————————————————————————————————————————————————————————")
        # fmt: on
        self._logger.info(f"Using flexivsimplugin v{flexivsimplugin.__version__}")

        # Create world
        self._world = World(
            stage_units_in_meters=1.0,
            physics_dt=physics_dt,
            rendering_dt=render_dt,
            set_defaults=False,
        )

        # Enable GPU dynamics if specified
        if config.get("gpu_dynamics", False):
            self._world.get_physics_context().enable_gpu_dynamics(True)

        # Load environment and reset world
        env_usd = config.get("env_usd", "")
        if env_usd:
            # Add user-provided environment to stage
            add_reference_to_stage(usd_path=env_usd, prim_path="/World")
        else:
            # Add empty environment to stage
            self._world.scene.add_default_ground_plane()
        self._world.reset()

        # Add cameras
        self._cameras = []
        for c in config.get("cameras", []):
            cam_name = c["name"]
            pos_in_world = [float(c["position"][i]) for i in ["x", "y", "z"]]
            ori_in_world = [float(c["orientation"][i]) for i in ["w", "x", "y", "z"]]
            camera = Camera(
                prim_path="/World/" + cam_name,
                frequency=c["fps"],
                resolution=tuple(c["resolution"]),
                position=pos_in_world,
                orientation=ori_in_world,
            )
            camera.set_focal_length(c["focal_length"])
            # Use the same camera axes as the Isaac Sim UI
            camera.set_world_pose(
                position=pos_in_world, orientation=ori_in_world, camera_axes="usd"
            )
            self._cameras.append(camera)
            self._logger.info(
                f"Added camera [/World/{cam_name}] located at {pos_in_world} {ori_in_world} in world"
            )

        # Stop the timeline while robots and tools are added. While it plays, PhysX parses every
        # stage change on its own, so a tool referenced before its mount joint exists is parsed
        # outside the robot articulation and never joins it (a second gripper then has no DoFs).
        # Stopped, PhysX parses each robot with its tools in one go at the next reset.
        self._world.stop()

        # Create data struct for all robots and add them to stage
        self._robots = []
        for r in config.get("robots", []):
            # Parse config of this robot. A robot is driven by one controller, `serial_number`, or,
            # like an AICO2 on Elements Studio v3.11.x, by several, `controllers`: one simulated
            # robot in Elements Studio per arm, each listing its joints in its controller order, and
            # in `velocity_joints` those it commands by velocity, as v3.11.x does its external axes.
            if "controllers" in r:
                controllers_cfg = r["controllers"]
                if not controllers_cfg or any(not c.get("joints") for c in controllers_cfg):
                    raise ValueError("Each of a robot's `controllers` needs its `serial_number` and `joints`")
            else:
                controllers_cfg = [{"serial_number": r["serial_number"], "joints": r.get("joint_order")}]
            usd_path = r["usd"]
            pos_in_world = [float(r["position"][i]) for i in ["x", "y", "z"]]
            ori_in_world = [float(r["orientation"][i]) for i in ["w", "x", "y", "z"]]

            # Determine from the serial number whether this model carries a wrist force-torque
            # sensor. The "s" variants report it, e.g. "Rizon 4s-ROn3YJ" / "Rizon10s-000001".
            # The model token before the dash may be written with or without a space
            # ("Rizon 4s" or "Rizon4s"), so normalize by stripping whitespace before matching.
            # The simulated sensor is that of a single-arm robot, driven by one controller.
            def ft_sensor(serial_number):
                model = serial_number.split("-")[0].strip().lower().replace(" ", "")
                return model in ("rizon4s", "rizon10s") and len(controllers_cfg) == 1

            has_ft_sensor = ft_sensor(controllers_cfg[0]["serial_number"])
            if has_ft_sensor:
                self._logger.info(
                    f"Robot [{controllers_cfg[0]['serial_number']}] is an 's' variant; wrist force-torque sensor enabled"
                )

            # Sanitize the serial number for use in a prim path, the same way the plugin
            # derives its own topic suffix, so both sides stay in agreement
            serial_num = robot_name_from_serial(controllers_cfg[0]["serial_number"])

            # Add this robot to stage
            prim_path = "/World/Flexiv/" + serial_num
            self._logger.info(
                f"Adding robot usd [{usd_path}] to stage at prim path [{prim_path}]"
            )
            add_reference_to_stage(usd_path=usd_path, prim_path=prim_path)

            # Robot joints in controller order, before any tool adds its own joints. The sim
            # messages carry joint values without names, so this order must match the controller's.
            # With several controllers, the robot's joints are theirs, each once, in the order
            # they are listed.
            if len(controllers_cfg) == 1:
                joint_names = controllers_cfg[0]["joints"] or controller_joint_order(prim_path)
                controllers_cfg[0]["joints"] = joint_names
            else:
                joint_names = []
                for c in controllers_cfg:
                    joint_names += [j for j in c["joints"] if j not in joint_names]

            # Attach tools (grippers) if the robot config declares any: a single `tool`, or a
            # `tools` list, e.g. one per arm of a dual-arm robot. Each tool USD is referenced onto
            # the robot and fixed to a flange at load time, so no pre-combined "<robot>_with_Grav"
            # asset is needed.
            tools = r.get("tools") or ([r["tool"]] if r.get("tool") else [])
            grippers = []
            end_effector_prim_name = r.get("end_effector", "flange")
            for i, tool in enumerate(tools):
                gripper, ee = self._attach_tool(prim_path, tool)
                grippers.append(
                    self.GripperData(
                        instance=gripper,
                        dout_open=int(tool.get("dout_open", 2 * i)),
                        dout_close=int(tool.get("dout_close", 2 * i + 1)),
                        controller=int(tool.get("controller", 0)),
                    )
                )
                ports = (grippers[-1].dout_open, grippers[-1].dout_close)
                if not all(0 <= port < SIM_PLUGIN_IO_PORTS for port in ports):
                    raise ValueError(
                        f"Robot [{serial_num}] tool {i} digital outputs {ports} out of range "
                        f"[0, {SIM_PLUGIN_IO_PORTS})"
                    )
                if not 0 <= grippers[-1].controller < len(controllers_cfg):
                    raise ValueError(f"Robot [{serial_num}] tool {i} names controller {grippers[-1].controller}, "
                                     f"but the robot has {len(controllers_cfg)}")
                if i == 0:
                    end_effector_prim_name = ee
            if not tools:
                self._logger.info("No tool configured; gripper control is not enabled")

            # The joints whose motor and spring Elements Studio simulates, see
            # controller_motor_joints()
            motor_joints = controller_motor_joints(
                serial_num, joint_names, controllers_cfg, r.get("keep_armature_joints")
            )

            # Add robot to stage
            robot = self._world.scene.add(
                FlexivSerial(
                    prim_path=prim_path,
                    name=serial_num,
                    end_effector_prim_name=end_effector_prim_name,
                    pos_in_world=pos_in_world,
                    ori_in_world=ori_in_world,
                    grippers=[g.instance for g in grippers],
                    has_ft_sensor=has_ft_sensor,
                    joint_names=joint_names,
                    controller_motor_joints=motor_joints,
                    motor_link_damping=MOTOR_LINK_DAMPING,
                )
            )

            # Initial joint positions [rad] in controller order. Without `initial_q`, start at the
            # home pose authored in the USD, the same SRDF home pose the controller starts from.
            initial_q = r.get("initial_q")
            if initial_q is None:
                home_q = usd_home_joint_positions(prim_path, robot.joint_names)
                missing = [n for n, q in zip(robot.joint_names, home_q) if q is None]
                if missing:
                    self._logger.warning(
                        f"Robot [{serial_num}] USD has no home position for joints {missing}; "
                        f"starting them at 0. Set `initial_q` to match the controller's home pose."
                    )
                initial_q = [0.0 if q is None else q for q in home_q]
            initial_q = [float(q) for q in initial_q]
            if len(initial_q) != robot.arm_dof:
                raise ValueError(
                    f"Robot [{serial_num}] initial_q has {len(initial_q)} values, but the robot "
                    f"has {robot.arm_dof} joints: {robot.joint_names}"
                )
            self._logger.info(
                f"Added robot [/World/Flexiv/{serial_num}] located at {pos_in_world} {ori_in_world} in world"
            )
            self._logger.info(
                f"Robot [{serial_num}] initial joint positions [rad]: "
                f"{np.round(initial_q, 4).tolist()}"
            )

            # Each joint is driven by the first controller that lists it
            controllers = []
            driven = set()
            for c in controllers_cfg:
                joints = list(c["joints"])
                unknown = [j for j in joints if j not in robot.joint_names]
                if unknown:
                    raise ValueError(f"Robot [{serial_num}] has no joints {unknown}: {robot.joint_names}")
                drives = [j for j in joints if j not in driven]
                driven.update(drives)
                velocity = [j for j in drives if j in (c.get("velocity_joints") or [])]
                torque = [j for j in drives if j not in velocity]
                name = robot_name_from_serial(c["serial_number"])
                controllers.append(
                    self.ControllerData(
                        name=name,
                        serial_number=c["serial_number"],
                        sim_plugin=flexivsimplugin.UserNode(name),
                        joints=joints,
                        positions=[robot.joint_names.index(j) for j in joints],
                        drives=drives,
                        drive_positions=[joints.index(j) for j in drives],
                        velocity_drives=velocity,
                        velocity_positions=[joints.index(j) for j in velocity],
                        torque_drives=torque,
                        torque_positions=[joints.index(j) for j in torque],
                        has_ft_sensor=ft_sensor(c["serial_number"]),
                    )
                )
                if len(controllers_cfg) > 1:
                    self._logger.info(f"Controller [{name}]: joints {joints}, drives {drives}, by velocity {velocity}")

            # Append single robot data struct
            self._robots.append(
                self.SingleRobotData(
                    name=serial_num,
                    prim_path=prim_path,
                    usd_path=usd_path,
                    instance=robot,
                    controllers=controllers,
                    grippers=grippers,
                    initial_q=initial_q,
                )
            )

        # Reset world once, which also initializes the robots
        self._world.reset()
        for robot in self._robots:
            self._logger.info(
                f"Robot [{robot.name}] joints whose motor Elements Studio simulates, with no "
                f"armature and an implicit damper of {MOTOR_LINK_DAMPING} Nm*s/rad: "
                f"{robot.instance.controller_motor_joints}"
            )

        # Initialize cameras
        for cam in self._cameras:
            cam.initialize()

        # Initialize other members
        self._reset_needed = False
        self._servo_cycle = 0

        # Add physics callback, once the robots it drives are initialized
        self._world.add_physics_callback("robot_step", callback_fn=self.on_physics_step)

        # Put robot to initial pose
        for robot in self._robots:
            robot.instance.teleport_to(robot.initial_q)

    def _find_flange_path(self, robot_prim_path: str, flange: str = "flange") -> str:
        """
        Resolve a flange prim path under a robot, tolerating the USD layouts in use.

        In the old flat layout the flange is a direct child (`<robot>/flange`); in
        the SimReady layout it is nested (`<robot>/Geometry/base_link/.../link7/
        flange`); a dual-arm asset has one per arm, prefixed with the arm
        (`left_arm_flange`, `right_arm_flange`). Return the direct
        path if it exists, else the prim named [flange] in the robot subtree, else
        the only prim whose name ends with "_<flange>".

        Params:
            robot_prim_path (str): Prim path of the robot articulation root.
            flange (str): Flange prim name, e.g. "right_arm_flange".

        Return:
            str: Full prim path of the flange.
        """
        stage = get_current_stage()
        direct = robot_prim_path + "/" + flange
        if stage.GetPrimAtPath(direct).IsValid():
            return direct
        root = stage.GetPrimAtPath(robot_prim_path)
        prims = list(Usd.PrimRange(root))
        for prim in prims:
            if prim.GetName() == flange:
                return prim.GetPath().pathString
        suffixed = [p.GetPath().pathString for p in prims if p.GetName().endswith("_" + flange)]
        if len(suffixed) == 1:
            return suffixed[0]
        if len(suffixed) > 1:
            names = [path.rsplit("/", 1)[-1] for path in suffixed]
            raise RuntimeError(
                f"Robot [{robot_prim_path}] has several flanges {names}; set `flange` in the "
                f"tool config to pick one"
            )
        raise RuntimeError(f"No [{flange}] prim found under [{robot_prim_path}]")

    def _attach_tool(self, robot_prim_path: str, tool: Dict):
        """
        Reference a tool (gripper) USD onto the arm and fix it to the flange.

        The tool USD, a gripper of flexiv_sim_assets, is added under
        `<robot_prim_path>/<prim_name>`. Its own articulation root and its fixed
        joint to the world are taken off, and a fixed joint mounts its root link
        (from the gripper profile) to the arm flange, so the tool joins the arm's
        articulation, as flexiv_sim_assets' attach/attach_usd.py attaches it. A
        ParallelGripper is then constructed from the built-in profile keyed by
        `prim_name`.

        Params:
            robot_prim_path (str): Prim path of the robot articulation root.
            tool (Dict): Tool config block with keys:
                usd (str): Path to the tool USD (already resolved to absolute).
                prim_name (str): GRIPPER_PROFILES key; also the mount prim name
                    unless mount_name is given.
                mount_name (str, optional): Mount prim name, which must be unique
                    per robot, e.g. to attach one gripper per arm.
                flange (str, optional): Flange prim to mount on. Defaults to
                    "flange"; required on a dual-arm robot.

        Return:
            (ParallelGripper, str): The gripper instance and the end-effector prim
            name RELATIVE to the robot prim (e.g. "grav/Geometry/.../right_finger_tip").
        """
        usd_path = tool["usd"]
        prim_name = tool["prim_name"]
        profile = GRIPPER_PROFILES.get(prim_name)
        if profile is None:
            raise ValueError(
                f"No gripper profile for tool prim_name [{prim_name}]. "
                f"Known: {sorted(GRIPPER_PROFILES)}"
            )

        mount_name = tool.get("mount_name", prim_name)
        tool_prim_path = robot_prim_path + "/" + mount_name
        self._logger.info(
            f"Attaching tool usd [{usd_path}] at prim path [{tool_prim_path}]"
        )
        add_reference_to_stage(usd_path=usd_path, prim_path=tool_prim_path)

        # Not a robot of its own: no articulation root, and no joint to the world, a
        # joint one of whose bodies is no rigid body (the asset's root_joint).
        stage = get_current_stage()
        tool_prim = stage.GetPrimAtPath(tool_prim_path)
        for schema in TOOL_ROOT_SCHEMAS:
            tool_prim.RemoveAppliedSchema(schema)
        world_joints = []
        for prim in Usd.PrimRange(tool_prim):
            joint = UsdPhysics.Joint(prim)
            if not joint:
                continue
            for targets in (joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()):
                if not targets or not stage.GetPrimAtPath(targets[0]).HasAPI(UsdPhysics.RigidBodyAPI):
                    world_joints.append(prim)
                    break
        for prim in world_joints:
            prim.SetActive(False)

        # Fix the gripper's root link to the flange. The gripper's root frame is its
        # mount, so both local anchors are identity.
        # The flange may be a rigid body (older assets) or a site, a plain frame
        # with no physics (SimReady assets). A joint body may be any xformable: for
        # a site, USD physics attaches the joint to the site's rigid-body parent
        # (link7 or link7_distal), with the anchor at the site's pose on it.
        flange_path = self._find_flange_path(robot_prim_path, tool.get("flange", "flange"))
        mount_body_path = tool_prim_path + "/" + profile["mount_body"]
        mount_joint_path = tool_prim_path + "/flange_to_" + profile["mount_body"].rsplit("/", 1)[-1]
        mount = UsdPhysics.FixedJoint.Define(stage, mount_joint_path)
        mount.CreateBody0Rel().SetTargets([Sdf.Path(flange_path)])
        mount.CreateBody1Rel().SetTargets([Sdf.Path(mount_body_path)])
        mount_prim = mount.GetPrim()
        mount_prim.CreateAttribute("physics:localPos0", Sdf.ValueTypeNames.Point3f).Set(
            Gf.Vec3f(0, 0, 0))
        mount_prim.CreateAttribute("physics:localPos1", Sdf.ValueTypeNames.Point3f).Set(
            Gf.Vec3f(0, 0, 0))
        mount_prim.CreateAttribute("physics:localRot0", Sdf.ValueTypeNames.Quatf).Set(
            Gf.Quatf(1, 0, 0, 0))
        mount_prim.CreateAttribute("physics:localRot1", Sdf.ValueTypeNames.Quatf).Set(
            Gf.Quatf(1, 0, 0, 0))

        end_effector_prim_name = mount_name + "/" + profile["ee"]
        # One driven joint, which the fingers' joints mimic
        gripper = ParallelGripper(
            end_effector_prim_path=robot_prim_path + "/" + end_effector_prim_name,
            joint_prim_names=[profile["joint"]],
            joint_opened_positions=np.array([profile["opened"]]),
            joint_closed_positions=np.array([profile["closed"]]),
            use_mimic_joints=True,
        )
        self._logger.info(
            f"Tool [{prim_name}] attached to [{flange_path}] as [{mount_name}]; gripper "
            f"control enabled (ee=[{end_effector_prim_name}])"
        )
        return gripper, end_effector_prim_name

    def on_physics_step(self, dt) -> None:
        """
        Physics call back to host the real-time joint control loop. The loop period of this callback is provided by [dt].

        Params:
            dt (float): Loop period, same as [physics_dt] [sec].
        """
        for robot in self._robots:
            # Publish fresh robot states to all Flexiv Nodes before doing anything else: to each
            # controller, its own joints
            q, dq = robot.instance.q, robot.instance.dq
            for controller in robot.controllers:
                controller_q = [q[i] for i in controller.positions]
                controller_dq = [dq[i] for i in controller.positions]
                if controller.has_ft_sensor:
                    # "s" variants also report a simulated wrist 6-DoF force-torque sensor reading
                    wrist_force, wrist_torque = robot.instance.wrist_wrench
                    robot_states = flexivsimplugin.SimRobotStates(
                        self._servo_cycle, controller_q, controller_dq, wrist_force, wrist_torque
                    )
                else:
                    robot_states = flexivsimplugin.SimRobotStates(self._servo_cycle, controller_q, controller_dq)
                controller.sim_plugin.SendRobotStates(robot_states)

        for robot in self._robots:
            for index, controller in enumerate(robot.controllers):
                self._step_controller(robot, index, controller)

        # Increment server cycle
        self._servo_cycle += 1

    def _drive(self, robot, controller) -> None:
        """Hand the joints a controller drives to its commands: torques, or velocities."""
        if controller.torque_drives:
            robot.instance.switch_control_mode("effort", controller.torque_drives)
        if controller.velocity_drives:
            robot.instance.drive_velocities(controller.velocity_drives, VELOCITY_DRIVE_DAMPING)

    def _step_controller(self, robot, index, controller) -> None:
        """
        Apply one controller's commands to the joints it drives, and its digital outputs to its
        grippers, or hold those joints while it is disconnected.

        Params:
            robot (SingleRobotData): The robot.
            index (int): The controller's index in robot.controllers.
            controller (ControllerData): The controller.
        """
        if controller.sim_plugin.connected():
            # Upon reconnection, set joint torque control mode
            if not controller.last_connected:
                self._logger.info(f"Connected to robot [{controller.name}]")
                self._drive(robot, controller)

            # Wait for new commands to arrive before proceeding current cycle
            timeout_ms = 100
            if controller.sim_plugin.WaitForRobotCommands(timeout_ms):
                # Apply joint torques. The command carries one value per controller joint, in
                # controller order; a size mismatch means the controller's robot model does
                # not match this USD, so apply nothing rather than drive the wrong joints.
                target_drives = controller.sim_plugin.robot_commands().target_drives
                if len(target_drives) == len(controller.joints):
                    if controller.torque_drives:
                        robot.instance.apply_torques(
                            [target_drives[i] for i in controller.torque_positions], controller.torque_drives
                        )
                    if controller.velocity_drives:
                        robot.instance.apply_velocities(
                            [target_drives[i] for i in controller.velocity_positions], controller.velocity_drives
                        )
                elif not controller.size_error_logged:
                    self._logger.error(
                        f"Robot [{controller.name}] received {len(target_drives)} joint commands, "
                        f"but it has {len(controller.joints)} joints in the USD, "
                        f"{controller.joints}; check that the robot model in Elements "
                        f"Studio matches the configured USD. Commands are ignored."
                    )
                    controller.size_error_logged = True
            else:
                self._logger.warning(f"Missed 1 message from [{controller.name}]")

            # Gripper control based on digital output signals. Each gripper has its own pair
            # of ports, DOUT[0] / DOUT[1] for the first gripper by default: open / close.
            dout_list = list(
                controller.sim_plugin.robot_commands().digital_outputs
            )  # Convert map to list
            for i, gripper in enumerate(robot.grippers):
                if not dout_list or gripper.controller != index:
                    continue
                if dout_list[gripper.dout_open]:
                    # Ignore if already opened
                    if gripper.status != GripperStatus.OPENED:
                        self._logger.info(f"Opening gripper {i}")
                        gripper.instance.open()
                        gripper.status = GripperStatus.OPENED
                if dout_list[gripper.dout_close]:
                    # Ignore if already closed
                    if gripper.status != GripperStatus.CLOSED:
                        self._logger.info(f"Closing gripper {i}")
                        gripper.instance.close()
                        gripper.status = GripperStatus.CLOSED

            controller.last_connected = True
        else:
            if controller.last_connected:
                # Upon disconnection, transit the joints it drives from torque control to
                # position control, to hold their current pose
                self._logger.error(f"Disconnected from robot [{controller.name}]")
                robot.instance.switch_control_mode("position", controller.drives)
                q = robot.instance.q
                robot.instance.teleport_to(
                    [q[robot.instance.joint_names.index(j)] for j in controller.drives], controller.drives
                )
                for gripper in robot.grippers:
                    if gripper.controller == index:
                        gripper.status = GripperStatus.INIT
            controller.last_connected = False

    def run(self) -> None:
        """
        Poll world step, which will step physics and rendering with specified physics_dt and render_dt.
        """
        while simulation_app.is_running():
            self._world.step(render=True)
            # Reset world if needed
            if self._world.is_stopped() and not self._reset_needed:
                self._reset_needed = True
                for robot in self._robots:
                    for controller in robot.controllers:
                        controller.last_connected = False
            if self._world.is_playing():
                if self._reset_needed:
                    self._world.reset()
                    self._reset_needed = False
                    # Put robot to initial pose
                    for robot in self._robots:
                        robot.instance.switch_control_mode("position")
                        robot.instance.teleport_to(robot.initial_q)
                for robot in self._robots:
                    for controller in robot.controllers:
                        self._update_calibration(robot, controller)

    def _update_calibration(self, robot, controller) -> None:
        """
        Calibrate a robot once it is connected, see the BridgeRunner docstring: start the RDK
        sync, then apply its result once it arrives.

        Params:
            robot (SingleRobotData): The robot to calibrate.
            controller (ControllerData): Its controller, whose calibration RDK pulls.
        """
        if controller.kinematics_sync is None:
            if controller.calibration_tried or not controller.last_connected:
                return
            controller.calibration_tried = True
            if len(robot.controllers) > 1:
                self._logger.warning(
                    f"Robot [{controller.name}] is not calibrated: calibrating a robot driven by "
                    f"several controllers is not supported, so it keeps the nominal kinematics"
                )
                return
            try:
                asset = find_layers(robot.usd_path)[0]
                chains_for_model(asset)
                template = template_path(asset, robot.usd_path)
            except (ValueError, FileNotFoundError) as e:
                self._logger.warning(f"Robot [{robot.name}] is not calibrated: {e}")
                return
            self._logger.info(f"Pulling the calibration of robot [{controller.serial_number}] through RDK")
            controller.kinematics_sync = KinematicsSync(controller.serial_number, template)
            return

        try:
            kine = controller.kinematics_sync.poll()
        except Exception as e:  # noqa: BLE001 -- any failure leaves the nominal kinematics
            controller.kinematics_sync = None
            self._logger.warning(
                f"Could not pull the calibration of robot [{controller.serial_number}] through RDK, so "
                f"it keeps the nominal kinematics of its USD. Check that Remote Mode is on in "
                f"Elements Studio. {e}"
            )
            return
        if kine is None:
            return
        controller.kinematics_sync = None

        # Apply with the world stopped, then reset it so the physics engine parses the
        # calibrated robot. The reset puts every robot back at its USD pose, so each is
        # teleported back to where it was.
        q = {r.name: list(r.instance.q) for r in self._robots}
        self._world.stop()
        try:
            n = apply_calibration_to_stage(
                get_current_stage(), robot.prim_path, robot.usd_path, kine
            )
        except Exception as e:  # noqa: BLE001 -- e.g. kinematics that do not fit the USD
            n = None
            self._logger.warning(
                f"Could not apply the calibration of robot [{controller.serial_number}], so it keeps "
                f"the nominal kinematics of its USD: {e}"
            )
        self._world.reset()
        for r in self._robots:
            for c in r.controllers:
                if c.last_connected:
                    self._drive(r, c)
                else:
                    r.instance.switch_control_mode("position", c.drives)
            r.instance.teleport_to(q[r.name])
            for gripper in r.grippers:
                gripper.status = GripperStatus.INIT
        if n is not None:
            self._logger.info(f"Calibrated robot [{robot.name}]: {n} values of its USD overridden")


def controller_motor_joints(
    serial_num: str, joint_names: List[str], controllers_cfg: List[Dict], keep: Optional[List[str]]
) -> List[str]:
    """
    The joints of a robot whose motor and spring Elements Studio simulates: those its controllers
    drive by torque, except the robot's `keep_armature_joints`.

    Elements Studio simulates each Flexiv joint as a motor and a spring: it integrates the motor,
    the motor's reflected inertia included, and sends the torque of the spring and its damper. The
    robot models carry that inertia too, as each joint's armature, for simulations without
    Elements Studio, so FlexivSerial sets it to 0, and applies the damper implicitly. Studio
    commands every Flexiv joint by torque, and a joint on a servo drive, which it simulates no
    motor for, by velocity, as `velocity_joints` says. So the joints it drives by torque are those
    it simulates a motor for. `keep_armature_joints` lists any that are not.

    Params:
        serial_num (str): The robot's serial number, for the error message.
        joint_names (List[str]): The robot's joints.
        controllers_cfg (List[Dict]): Its controllers' configs, each with its `joints` and any
            `velocity_joints`. Each joint is driven by the first controller that lists it.
        keep (Optional[List[str]]): The robot's `keep_armature_joints`.

    Return:
        List[str]: Joint names.
    """
    keep = list(keep or [])
    unknown = [j for j in keep if j not in joint_names]
    if unknown:
        raise ValueError(f"Robot [{serial_num}] keep_armature_joints names joints it does not have: {unknown}")
    driven, torque = set(), []
    for c in controllers_cfg:
        for j in c["joints"]:
            if j in driven:
                continue
            driven.add(j)
            if j not in (c.get("velocity_joints") or []):
                torque.append(j)
    return [j for j in joint_names if j in torque and j not in keep]


def resolve_usd_paths(config):
    """Resolve relative ``usd`` / ``env_usd`` paths in the config.

    Relative paths are resolved against the root of this repo, so the shipped
    configs point at the robot USDs under ``assets/`` and the scenes under
    ``examples/assets/`` from any working directory. Absolute paths are left
    unchanged.
    """

    def resolve(path):
        if path and not os.path.isabs(path):
            return os.path.join(REPO_DIR, path)
        return path

    if config.get("env_usd"):
        config["env_usd"] = resolve(config["env_usd"])
    for robot in config.get("robots", []):
        if robot.get("usd"):
            robot["usd"] = resolve(robot["usd"])
        for tool in robot.get("tools") or ([robot["tool"]] if robot.get("tool") else []):
            if tool.get("usd"):
                tool["usd"] = resolve(tool["usd"])
    return config


def main():
    # Create runner to handle everything
    runner = BridgeRunner(
        physics_dt=1.0 / PHYSICS_FREQ,
        render_dt=1.0 / RENDER_FREQ,
        config=resolve_usd_paths(yaml.safe_load(open(args.config))),
    )
    runner.run()
    simulation_app.close()


if __name__ == "__main__":
    main()
