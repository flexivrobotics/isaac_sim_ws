#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Move the arms of one or more robots between their home and zero poses, all at once: the "home"
# and "zero" group states of each robot's SRDF. The Home primitive moves an arm to its home pose,
# and the zero pose has every arm joint at 0.
#
# Give it both arms of an AICO2 to move them together. Elements Studio v3.11.x simulates each arm of
# an AICO2 as its own robot, in its own Elements Studio, so each arm has its own serial number. The
# torso's joints stay where they are.
#
# Needs flexivrdk 1.9, the RDK release line of Elements Studio v3.11.x. Enable Remote Mode in each
# Elements Studio first, then run, e.g. for an AICO2-4:
#   python3 home_zero_motion.py "Rizon 4-123456" "Rizon 4R-654321" --cycles 2

import sys
import time
import argparse
import logging
import flexivrdk  # pip install "flexivrdk==1.9.*", the RDK release line of Elements Studio v3.11.x

from joint_swing import arm_and_external_deg, move_j, wait_until_reached, wait_until_settled

logging.basicConfig(level=logging.INFO, format="[%(asctime)s] [Example] [%(levelname)s] %(message)s")
logger = logging.getLogger()

# The SRDF's zero group state: every arm joint at 0 [deg]
ZERO_DEG = [0.0] * 7

# Longest a move between home and zero may take [s]
MOVE_TIMEOUT = 30.0


def enable(robot, serial_number):
    """Clear a fault, enable the robot and switch it to primitive execution.

    Returns:
        False if a fault can't be cleared.
    """
    if robot.fault():
        logger.warning(f"{serial_number} is in fault, trying to clear ...")
        if not robot.ClearFault():
            logger.error(f"The fault of {serial_number} can't be cleared")
            return False
    logger.info(f"Enabling {serial_number} ...")
    robot.Enable()
    while not robot.operational():
        time.sleep(1)
    robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    return True


def wait_until_moving_or_still(robot, timeout=2.0):
    """Give a new primitive time to start, so a check for the end doesn't pass before it starts.
    An arm that is already at its target doesn't move at all."""
    start = time.time()
    while time.time() - start < timeout:
        if any(abs(dq) > 0.005 for dq in robot.states().dq):
            return
        time.sleep(0.02)


def move_all(robots, targets_deg, externals_deg):
    """MoveJ every robot's arm to its target at once, keeping the external axes where they are,
    and wait until every arm has reached it and stopped."""
    for robot, target, external in zip(robots, targets_deg, externals_deg):
        move_j(robot, target, external)
    for robot, target in zip(robots, targets_deg):
        wait_until_reached(robot, target, timeout=MOVE_TIMEOUT)
        # Let the arm come to rest before the next move: preempting a MoveJ while the arm still
        # moves commands a sudden reversal, which trips collision detection
        wait_until_settled(robot)


def main():
    argparser = argparse.ArgumentParser()
    argparser.add_argument(
        "robot_sn", nargs="+", help="Serial number of each robot, e.g. both arms of an AICO2"
    )
    argparser.add_argument("--cycles", type=int, default=2, help="Number of moves to zero and back")
    args = argparser.parse_args()

    robots = [flexivrdk.Robot(sn) for sn in args.robot_sn]
    for robot, sn in zip(robots, args.robot_sn):
        if not enable(robot, sn):
            return 1
    logger.info("Every robot is operational")

    # The Home primitive moves to the SRDF's home pose. RDK doesn't give the home pose itself, so
    # read it back once the arm is there.
    logger.info("Moving to the home pose")
    for robot in robots:
        robot.ExecutePrimitive("Home", {})
    for robot in robots:
        wait_until_moving_or_still(robot)
    for robot in robots:
        wait_until_settled(robot, timeout=MOVE_TIMEOUT)
    homes_deg = []
    externals_deg = []
    for robot, sn in zip(robots, args.robot_sn):
        home, external = arm_and_external_deg(robot)
        homes_deg.append(home)
        externals_deg.append(external)
        logger.info(f"{sn} home [deg]: {[round(q, 1) for q in home]}")

    zeros_deg = [ZERO_DEG] * len(robots)
    for cycle in range(args.cycles):
        logger.info(f"Cycle {cycle + 1}: moving to the zero pose")
        move_all(robots, zeros_deg, externals_deg)
        logger.info(f"Cycle {cycle + 1}: moving to the home pose")
        move_all(robots, homes_deg, externals_deg)

    logger.info("Back at home, done")
    return 0


if __name__ == "__main__":
    sys.exit(main())
