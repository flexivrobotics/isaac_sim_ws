#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Checks that a robot follows streamed RDK joint commands, not only primitives.
#
# joint_swing.py and contact_force_check.py move the robot with primitives. A
# controller that can't read an RDK release's streamed commands, e.g. because its
# message has a field the release lacks, drops them without a log or a fault: the
# robot just stays where it is. This moves every arm 5 deg on every joint with
# SendJointPosition (non-real-time joint position control), checks that it got
# there, and moves it back.
#
# Run it with the bridge app's Python while the bridge app runs, e.g.
#   python3 stream_check.py "Enlight L-123456"
# It prints a last line "RESULT PASS: ..." or "RESULT FAIL: ...", and exits 0 on a
# pass, 1 on a failure, and 2 for an RDK without grouped joint commands (1.x),
# which it doesn't check.


import argparse
import math
import sys
import time

OFFSET_DEG = 5.0
# How close each joint must come to its target
TOLERANCE_DEG = 0.5
TIMEOUT_S = 15.0
SEND_PERIOD_S = 0.1


def worst_error_deg(q_rad: dict, targets_rad: dict) -> float:
    """The largest distance of any joint of any group from its target, in degrees."""
    worst = 0.0
    for group, target in targets_rad.items():
        for q, t in zip(q_rad[group], target):
            worst = max(worst, abs(math.degrees(q - t)))
    return worst


def verdict(start_rad: dict, end_rad: dict, targets_rad: dict) -> tuple[bool, str]:
    """Whether the arms reached their targets, and what to report.

    Args:
        start_rad: Each group's joint positions before the commands.
        end_rad: After them.
        targets_rad: The commanded positions.
    """
    error = worst_error_deg(end_rad, targets_rad)
    moved = worst_error_deg(end_rad, start_rad)
    if error <= TOLERANCE_DEG:
        return True, f"every joint followed streamed joint positions {OFFSET_DEG:g} deg out, within {error:.2f} deg"
    if moved < 0.1:
        return False, ("the arms didn't move: the controller ignores this RDK's streamed commands "
                       "(a message mismatch between RDK and Studio drops them without a log)")
    return False, f"the arms moved {moved:.2f} deg but stopped {error:.2f} deg from the target"


def move(robot, flexivrdk, targets_rad: dict) -> None:
    """Streams the targets until every joint is there, or the timeout."""
    cmds = {}
    for group, target in targets_rad.items():
        n = len(target)
        cmds[group] = flexivrdk.NrtJointPositionCmd(target, [0.0] * n, [0.5] * n, [1.0] * n)
    deadline = time.time() + TIMEOUT_S
    while time.time() < deadline:
        if robot.fault():
            raise RuntimeError("the robot faulted while following the streamed commands")
        robot.SendJointPosition(cmds)
        states = robot.states()
        if worst_error_deg({g: states[g].q for g in targets_rad}, targets_rad) <= TOLERANCE_DEG:
            return
        time.sleep(SEND_PERIOD_S)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Checks that a robot follows streamed RDK joint commands, not only primitives.")
    parser.add_argument("robot_sn", help="the robot's serial number, as RDK knows it")
    args = parser.parse_args()

    import flexivrdk

    if not hasattr(flexivrdk, "NrtJointPositionCmd"):
        print("RESULT SKIP: this flexivrdk has no NrtJointPositionCmd")
        return 2
    robot = flexivrdk.Robot(args.robot_sn)
    if robot.fault():
        print(f"RESULT FAIL: {args.robot_sn} is in fault before the check")
        return 1
    robot.ServoOn()
    deadline = time.time() + 20
    while not robot.operational() and time.time() < deadline:
        time.sleep(0.5)
    groups = list(robot.info().single_arm_groups)
    states = robot.states()
    start = {g: list(states[g].q) for g in groups}
    targets = {g: [q + math.radians(OFFSET_DEG) for q in start[g]] for g in groups}

    robot.SwitchMode(flexivrdk.Mode.NRT_JOINT_POSITION)
    try:
        move(robot, flexivrdk, targets)
    except RuntimeError as e:
        print(f"RESULT FAIL: {e}")
        return 1
    states = robot.states()
    ok, detail = verdict(start, {g: list(states[g].q) for g in groups}, targets)
    if ok:
        try:
            move(robot, flexivrdk, start)
        except RuntimeError as e:
            print(f"RESULT FAIL: on the way back, {e}")
            return 1
    robot.SwitchMode(flexivrdk.Mode.NRT_PRIMITIVE_EXECUTION)
    print(f"RESULT {'PASS' if ok else 'FAIL'}: {detail}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
