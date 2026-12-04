#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Check force control in simulation: move the robot's flange down close to a
# surface with MoveL, find the surface with the Contact primitive, press on it
# with the target force with MoveHybridLite, check that the measured contact
# force is within a tolerance of the target while the flange rests on the
# surface, then return to the home pose with MoveJ. The surface is below the
# flange's home position: the ground, or for a robot whose flange can't reach
# the ground, the top of a block or table, given with --surface-z.
#
# Contact only moves until it feels the force, then holds its position, so the
# force it leaves depends on how hard the flange hit the surface; MoveHybridLite
# controls the force itself. The force comes back through the whole loop: Isaac
# Sim's contact with the surface, the joint torques or the wrist sensor's reading
# it causes, and Elements Studio's estimate of the external wrench from them. So
# a pass shows Isaac Sim's physics and Studio's force control agree.
#
# Needs flexivrdk 2.x, the RDK release line of Elements Studio v3E.x, a
# simulated robot without a tool. On a robot with several arms it uses the
# first. Enable Remote Mode in Elements Studio first, then run, e.g.
#   python3 contact_force_check.py "Enlight L-123456" --force 10
#   python3 contact_force_check.py "MICO Plus-123456" --surface-z 0.312
# For a MICO Plus, start the bridge app with examples/assets/mico_plus_table_env.usda as
# env_usd: the empty environment with a 0.312 m table below the left flange.

import sys
import time
import math
import argparse
import logging
import flexivrdk  # pip install "flexivrdk==2.*", the RDK release line of Elements Studio v3E.x

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] [Example] [%(levelname)s] %(message)s")
logger = logging.getLogger()

# The flange points straight down: a half turn about the world's y axis
FLANGE_DOWN_DEG = [0.0, 180.0, 0.0]
WORLD = ["WORLD", "WORLD_ORIGIN"]
# How far the pressing flange may be from the surface [m]: farther, and the force
# did not come from the surface
SURFACE_TOLERANCE = 0.003


class Arm:
    """One arm of the robot, as a joint group: its primitives and its states."""

    def __init__(self, robot, group):
        self.robot = robot
        self.group = group

    def execute(self, name, params):
        self.robot.ExecutePrimitive({self.group: flexivrdk.PrimitiveArgs(name, params)})

    def primitive_state(self, name):
        states = self.robot.primitive_states().get(self.group)
        return states.names_and_values.get(name) if states else None

    def states(self):
        return self.robot.states()[self.group]


def wait_for_state(arm, name, timeout, trace=None):
    """Block until the arm's executing primitive's boolean state `name` is true, e.g. reachedTarget.

    trace, if given, is called every 0.25 s while waiting, e.g. to log the contact force.
    """
    start = time.time()
    last_trace = 0.0
    while time.time() - start < timeout:
        if trace and time.time() - last_trace >= 0.25:
            trace()
            last_trace = time.time()
        if arm.robot.fault():
            if trace:
                trace()
            raise RuntimeError(f"Fault occurred on the connected robot while waiting for [{name}]")
        if arm.primitive_state(name):
            return
        time.sleep(0.05)
    raise RuntimeError(f"Timed out after {timeout} s waiting for primitive state [{name}]")


def wait_until_settled(arm, timeout=15.0):
    """Block until every joint of the arm has stopped moving."""
    start = time.time()
    still = 0
    while time.time() - start < timeout:
        if arm.robot.fault():
            raise RuntimeError("Fault occurred on the connected robot")
        still = 0 if any(abs(dq) > 0.005 for dq in arm.states().dq) else still + 1
        if still >= 25:  # 0.5 s without motion
            return
        time.sleep(0.02)
    raise RuntimeError("Timed out waiting for the arm to settle")


def contact_force(arm, direction):
    """The measured external force along the contact direction, pushing back, in N."""
    f = arm.states().tcp_wrench[:3]
    return -sum(fi * di for fi, di in zip(f, direction))


def wait_until_still(arm, timeout=10.0):
    """Block until every joint of the arm has stopped moving, in a fault or not, or the timeout."""
    start = time.time()
    still = 0
    while time.time() - start < timeout and still < 50:  # 1 s without motion
        still = 0 if any(abs(dq) > 0.005 for dq in arm.states().dq) else still + 1
        time.sleep(0.02)


def return_home(robot, arm, home_deg):
    """Clear a fault, if any, and MoveJ the arm back to its home pose, so the robot is left usable."""
    was_faulted = robot.fault()
    for _ in range(3):
        if not robot.fault():
            break
        # Cleared while the arm still moves after its stop, the fault comes straight back
        wait_until_still(arm)
        logger.info("Clearing the fault ...")
        robot.ClearFault()
    if robot.fault():
        logger.error("The fault can't be cleared; clear it in Elements Studio")
        return
    if was_faulted:
        robot.ServoOn()
        deadline = time.time() + 20
        while not robot.operational() and time.time() < deadline:
            time.sleep(0.5)
        robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    logger.info("MoveJ back to the home pose")
    arm.execute("MoveJ", {"target": flexivrdk.JPos(home_deg)})
    wait_for_state(arm, "reachedTarget", 30)
    wait_until_settled(arm)


def log_force(arm):
    """Log the flange height, the estimated external force, and the wrist sensor's raw reading."""
    states = arm.states()
    f_ext = [round(v, 2) for v in states.tcp_wrench[:3]]
    f_raw = [round(v, 2) for v in states.raw_ft_sensor[:3]]
    logger.info(f"  flange z {states.flange_pose[2]:+.4f} m, external force in world {f_ext} N, "
                f"wrist sensor raw {f_raw} N, Contact's force {arm.primitive_state('curContactForce')}")


def main():
    argparser = argparse.ArgumentParser(description=__doc__)
    argparser.add_argument("robot_sn", help="Serial number of the robot, e.g. Enlight L-123456")
    argparser.add_argument("--force", type=float, default=10.0, help="Target contact force [N] (default 10)")
    argparser.add_argument("--contact-vel", type=float, default=0.02, help="Approach speed in contact [m/s] (default 0.02)")
    argparser.add_argument("--height", type=float, default=0.05,
                           help="Height of the flange above the surface where the contact starts [m] (default 0.05)")
    argparser.add_argument("--surface-z", "--ground-z", dest="surface_z", type=float, default=0.0,
                           help="Height of the surface the flange touches, in the world frame: the ground, or the top "
                                "of a block or table below the flange's home position [m] (default 0, the ground)")
    argparser.add_argument("--hold", type=float, default=3.0, help="How long to press before measuring [s] (default 3)")
    argparser.add_argument("--tolerance", type=float, default=2.0, help="Allowed force error [N] (default 2)")
    argparser.add_argument("--tolerance-pct", type=float, default=25.0,
                           help="Allowed force error, as a percentage of the target; the larger of the two applies (default 25)")
    args = argparser.parse_args()
    direction = [0.0, 0.0, -1.0]  # down, onto the surface

    robot = flexivrdk.Robot(args.robot_sn)
    if robot.fault():
        logger.warning("Fault occurred on the connected robot, trying to clear ...")
        if not robot.ClearFault():
            logger.error("Fault cannot be cleared, exiting ...")
            return 1
    logger.info("Servo on the robot ...")
    robot.ServoOn()
    while not robot.operational():
        time.sleep(1)
    arm = Arm(robot, list(robot.info().single_arm_groups)[0])
    logger.info(f"Arm: {arm.group.name}")
    robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)

    logger.info("Moving to home pose")
    arm.execute("Home", {})
    time.sleep(0.2)
    wait_until_settled(arm)
    home_deg = [math.degrees(q) for q in arm.states().q]
    x, y = arm.states().tcp_pose[:2]

    above = [x, y, args.surface_z + args.height]
    logger.info(f"MoveL to {[round(v, 3) for v in above]} m, the flange pointing down")
    arm.execute("MoveL", {"target": flexivrdk.Coord(above, FLANGE_DOWN_DEG, WORLD), "vel": 0.1})
    try:
        wait_for_state(arm, "reachedTarget", 30)
        wait_until_settled(arm)
    except RuntimeError as e:
        # Nothing touches the flange yet. A fault or a stall here usually means the start pose is
        # out of the arm's reach: near full stretch, the joints move fast for the flange's speed, and
        # the controller can take the difference between its model and the simulation for a collision.
        short = (arm.states().flange_pose[2] - above[2]) * 1000
        logger.info(
            f"RESULT FAIL: the flange didn't reach its start pose {args.height * 1000:.0f} mm above the surface "
            f"({e}), and stopped {short:.0f} mm above it, before touching anything. The pose may be out of the "
            f"arm's reach: give the robot a surface it reaches, e.g. a block or table below its flange, with --surface-z"
        )
        return_home(robot, arm, home_deg)
        return 1

    # Contact needs the force offset zeroed first, while nothing touches the robot
    logger.info("Zeroing the force/torque offset")
    arm.execute("ZeroFTSensor", {})
    wait_for_state(arm, "terminated", 15)

    logger.info(f"Contact down at {args.contact_vel} m/s until {args.force} N")
    arm.execute("Contact", {
        "contactCoord": "world",
        "contactDir": direction,
        "contactVel": args.contact_vel,
        "maxContactForce": args.force,
    })
    wait_for_state(arm, "terminated", 10 + 3 * args.height / args.contact_vel, trace=lambda: log_force(arm))
    reported = arm.primitive_state("curContactForce")
    logger.info(f"Contact stopped at {reported} N")

    # Press with the target force where Contact stopped: force control along the
    # TCP's z axis, which points down, into the surface. goalWrench is the wrench
    # the surface puts on the robot, so pressing down is a negative z force.
    x, y, z = arm.states().tcp_pose[:3]
    logger.info(f"MoveHybridLite: press with {args.force} N for {args.hold} s")
    arm.execute("MoveHybridLite", {
        "target": flexivrdk.Coord([x, y, z], FLANGE_DOWN_DEG, WORLD),
        "forceAxis": [0, 0, 1, 0, 0, 0],
        "goalWrench": [0.0, 0.0, -args.force, 0.0, 0.0, 0.0],
        "maxVel": 0.02,
    })
    start = time.time()
    while time.time() - start < args.hold:
        if robot.fault():
            log_force(arm)
            raise RuntimeError("Fault occurred on the connected robot while pressing")
        log_force(arm)
        time.sleep(0.25)

    # Average the force over 0.5 s, still pressing
    samples = []
    for _ in range(25):
        samples.append(contact_force(arm, direction))
        time.sleep(0.02)
    measured = sum(samples) / len(samples)
    allowed = max(args.tolerance, args.force * args.tolerance_pct / 100.0)
    flange_z = arm.states().flange_pose[2] - args.surface_z
    on_surface = abs(flange_z) <= SURFACE_TOLERANCE
    passed = abs(measured - args.force) <= allowed and on_surface
    logger.info(
        f"RESULT {'PASS' if passed else 'FAIL'}: measured {measured:.2f} N against the target {args.force:.2f} N "
        f"(allowed error {allowed:.2f} N); the flange is {flange_z * 1000:+.1f} mm from the surface "
        f"(allowed {SURFACE_TOLERANCE * 1000:.0f} mm); Contact stopped at {reported} N"
    )

    return_home(robot, arm, home_deg)
    logger.info("Back at home, done")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
