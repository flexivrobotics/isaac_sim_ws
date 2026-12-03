#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Check force control in simulation: move the robot's flange down close to the
# ground with MoveL, find the ground with the Contact primitive, press on it
# with the target force with MoveHybridLite, check that the measured contact
# force is within a tolerance of the target while the flange rests on the
# ground, then return to the home pose with MoveJ.
#
# Contact only moves until it feels the force, then holds its position, so the
# force it leaves depends on how hard the flange hit the ground; MoveHybridLite
# controls the force itself. The force comes back through the whole loop: Isaac
# Sim's contact with the ground, the joint torques or the wrist sensor's reading
# it causes, and Elements Studio's estimate of the external wrench from them. So
# a pass shows Isaac Sim's physics and Studio's force control agree.
#
# Needs flexivrdk 2.x, the RDK release line of Elements Studio v3E.x, a
# simulated single-arm robot without a tool, standing on Isaac Sim's ground at
# z = 0. On a robot with several arms it uses the first. Enable Remote Mode in
# Elements Studio first, then run, e.g.
#   python3 contact_force_check.py "Enlight L-123456" --force 10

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
# How far the pressing flange may be from the ground [m]: farther, and the force
# did not come from the ground
GROUND_TOLERANCE = 0.003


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
                           help="Height of the flange above the ground where the contact starts [m] (default 0.05)")
    argparser.add_argument("--ground-z", type=float, default=0.0, help="The ground's height in the world frame [m] (default 0)")
    argparser.add_argument("--hold", type=float, default=3.0, help="How long to press before measuring [s] (default 3)")
    argparser.add_argument("--tolerance", type=float, default=2.0, help="Allowed force error [N] (default 2)")
    argparser.add_argument("--tolerance-pct", type=float, default=25.0,
                           help="Allowed force error, as a percentage of the target; the larger of the two applies (default 25)")
    args = argparser.parse_args()
    direction = [0.0, 0.0, -1.0]  # down, onto the ground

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

    above = [x, y, args.ground_z + args.height]
    logger.info(f"MoveL to {[round(v, 3) for v in above]} m, the flange pointing down")
    arm.execute("MoveL", {"target": flexivrdk.Coord(above, FLANGE_DOWN_DEG, WORLD), "vel": 0.1})
    wait_for_state(arm, "reachedTarget", 30)
    wait_until_settled(arm)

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
    # TCP's z axis, which points down, into the ground. goalWrench is the wrench
    # the ground puts on the robot, so pressing down is a negative z force.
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
    flange_z = arm.states().flange_pose[2] - args.ground_z
    on_ground = abs(flange_z) <= GROUND_TOLERANCE
    passed = abs(measured - args.force) <= allowed and on_ground
    logger.info(
        f"RESULT {'PASS' if passed else 'FAIL'}: measured {measured:.2f} N against the target {args.force:.2f} N "
        f"(allowed error {allowed:.2f} N); the flange is {flange_z * 1000:+.1f} mm from the ground "
        f"(allowed {GROUND_TOLERANCE * 1000:.0f} mm); Contact stopped at {reported} N"
    )

    logger.info("MoveJ back to the home pose")
    arm.execute("MoveJ", {"target": flexivrdk.JPos(home_deg)})
    wait_for_state(arm, "reachedTarget", 30)
    wait_until_settled(arm)
    logger.info("Back at home, done")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
