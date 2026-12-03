#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Swing all joints of a robot's arm back and forth around the home pose, by
# alternating MoveJ primitives. Useful to see a simulated robot move in Isaac Sim,
# and to check the whole loop: the swing only finishes when the joint states
# coming back from Isaac Sim reach every target.
#
# Based on the RDK example intermediate1_non_realtime_joint_position_control.py,
# but uses primitive execution instead of streamed joint position commands.
#
# Needs flexivrdk 1.9, the RDK release line of Elements Studio v3.11.x. A robot
# on external axes, e.g. one arm of an AICO2 on its torso, swings its arm and
# keeps its external axes where they are. Enable Remote Mode in Elements Studio
# first, then run, e.g.
#   python3 joint_swing.py "Rizon 4-123456" --amplitude 6 --cycles 3

import sys
import time
import math
import argparse
import logging
import flexivrdk  # pip install "flexivrdk==1.9.*", the RDK release line of Elements Studio v3.11.x

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] [Example] [%(levelname)s] %(message)s")
logger = logging.getLogger()


def arm_and_external_deg(robot):
    """The arm's joint positions and the external axes' [deg]. RDK 1.9's joint states list the
    external axes first, then the arm."""
    q = [math.degrees(qi) for qi in robot.states().q]
    n_e = robot.info().DoF_e
    return q[n_e:], q[:n_e]


def wait_until_reached(robot, target_deg, tol_deg=0.5, timeout=10.0):
    """Block until every joint of the arm is within tol_deg of its target."""
    start = time.time()
    while time.time() - start < timeout:
        if robot.fault():
            raise RuntimeError("Fault occurred on the connected robot")
        arm, _ = arm_and_external_deg(robot)
        if max(abs(qi - t) for qi, t in zip(arm, target_deg)) < tol_deg:
            return
        time.sleep(0.02)
    raise RuntimeError("Timed out waiting for the arm to reach the target")


def wait_until_settled(robot, timeout=15.0):
    """Block until every joint of the arm has stopped moving, e.g. after Home."""
    start = time.time()
    still = 0
    while time.time() - start < timeout:
        if robot.fault():
            raise RuntimeError("Fault occurred on the connected robot")
        moving = any(abs(dq) > 0.005 for dq in robot.states().dq)
        still = 0 if moving else still + 1
        if still >= 25:  # 0.5 s without motion
            return
        time.sleep(0.02)
    raise RuntimeError("Timed out waiting for the arm to settle")


def move_j(robot, target_deg, external_deg):
    """MoveJ the arm to a target, keeping the external axes at theirs. RDK 1.9's JPos takes
    exactly 7 arm and 6 external axis positions."""
    external = (list(external_deg) + [0.0] * 6)[:6]
    robot.ExecutePrimitive("MoveJ", {"target": flexivrdk.JPos(target_deg, external)})


def main():
    argparser = argparse.ArgumentParser()
    argparser.add_argument("robot_sn", help="Serial number of the robot, e.g. Rizon 4-123456")
    argparser.add_argument("--amplitude", type=float, default=6.0, help="Swing amplitude [deg]")
    argparser.add_argument("--cycles", type=int, default=5, help="Number of swings (0: forever)")
    args = argparser.parse_args()

    robot = flexivrdk.Robot(args.robot_sn)

    # Clear fault on the connected robot if any
    if robot.fault():
        logger.warning("Fault occurred on the connected robot, trying to clear ...")
        if not robot.ClearFault():
            logger.error("Fault cannot be cleared, exiting ...")
            return 1

    # Enable the robot, make sure the E-stop is released
    logger.info("Enabling the robot ...")
    robot.Enable()
    while not robot.operational():
        time.sleep(1)
    logger.info("Robot is now operational")

    robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    logger.info("Moving to home pose")
    robot.ExecutePrimitive("Home", {})
    time.sleep(0.2)
    wait_until_settled(robot)

    home_deg, external_deg = arm_and_external_deg(robot)
    logger.info(f"Home joint positions [deg]: {[round(q, 1) for q in home_deg]}")
    if external_deg:
        logger.info(f"External axes, kept [deg]: {[round(q, 1) for q in external_deg]}")

    # Alternate between home + amplitude and home - amplitude on every joint
    cycle = 0
    sign = 1.0
    while args.cycles == 0 or cycle < 2 * args.cycles:
        target = [q + sign * args.amplitude for q in home_deg]
        move_j(robot, target, external_deg)
        wait_until_reached(robot, target)
        # Let the arm come to rest before reversing: preempting a MoveJ while the arm still
        # moves commands a sudden reversal, which trips collision detection
        wait_until_settled(robot)
        logger.info(f"Swing {cycle // 2 + 1}: {'+' if sign > 0 else '-'}{args.amplitude} deg reached")
        sign = -sign
        cycle += 1

    # Back to home
    move_j(robot, home_deg, external_deg)
    wait_until_reached(robot, home_deg)
    logger.info("Back at home, done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
