#!/usr/bin/env python3
# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Checks a whole setup end to end: Elements Studio, flexivsimplugin, the bridge
# app, the simulator and flexivrdk. Start the simulated robot in Elements Studio
# (External physics engine, Remote Mode over Ethernet, Connect), leave the bridge
# app stopped, and run this with the Python the bridge app runs with:
#
#   <python> tools/check_setup.py --config examples/single_arm_app_config.yaml
#
# where <python> is the bridge app's: Isaac Sim's python.sh, or the workspace's
# .venv/bin/python. It runs these steps in order, and prints one line per step:
#
#   connect              the plugin finds every robot of the config in Elements Studio
#   bridge_connect       the bridge app starts and connects to every robot
#   calibration          the bridge app calibrates the robot through RDK
#   fault_after_settle   no controller fault once the robot settled to its start pose
#   swing                tools/rdk/joint_swing.py swings every joint, with no fault or disconnect
#   contact              tools/rdk/contact_force_check.py presses on the ground with 10 N
#   stream               tools/rdk/stream_check.py: streamed joint positions move every arm
#   reconnect            the bridge app restarts while Elements Studio keeps running,
#                        then the fault check and one swing again
#
# Each line reads "<step> <PASS|FAIL|WARN> <detail>". It exits 0 when no step
# failed. The logs of every step are in the folder it prints first (--log-dir).
# It moves the robot: keep its workspace clear.

import argparse
import glob
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(REPO_ROOT, "tools")
# How long the bridge app may take to connect: the first Isaac Sim start compiles shaders
CONNECT_TIMEOUT_S = 900
RECONNECT_TIMEOUT_S = 300
CALIBRATION_TIMEOUT_S = 180
# The robot settles to its start pose after the bridge connects
SETTLE_S = 15
# The bridge app's log lines this reads
CONNECTED = "Connected to robot [{}]"
DISCONNECTED = "Disconnected from robot"
MISSED = "Missed 1 message"
CALIBRATED = "Calibrated robot"
CALIBRATION_STARTED = "Pulling the calibration"
NOT_CALIBRATED = "is not calibrated"
CALIBRATION_FAILED = re.compile(r"Could not (pull|apply) the calibration.*")


class Checker:
    """Runs the steps against the robots of one bridge config, and records their results."""

    def __init__(self, args: argparse.Namespace, serials: list[str], log_dir: str):
        self.args = args
        self.serials = serials
        self.log_dir = log_dir
        self.python = args.python or [sys.executable]
        self.bridge = None
        self.bridge_log = None
        self.results: list[tuple[str, str, str]] = []

    # --- results ------------------------------------------------------------------------------
    def step(self, name: str, status: str, detail: str = "") -> None:
        self.results.append((name, status, detail))
        line = f"{name} {status} {detail}".rstrip()
        print(line, flush=True)
        if self.args.results:
            with open(self.args.results, "a") as f:
                f.write(line + "\n")

    def failed(self) -> bool:
        return any(status == "FAIL" for _, status, _ in self.results)

    # --- processes ------------------------------------------------------------------------------
    def run(self, name: str, command: list[str], timeout: float) -> tuple[int, str]:
        """Runs a tool with the bridge app's Python; returns its exit code and output, also logged."""
        try:
            done = subprocess.run(self.python + command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                  text=True, errors="replace", timeout=timeout)
            rc, out = done.returncode, done.stdout
        except subprocess.TimeoutExpired as e:
            rc, out = 124, (e.stdout or b"").decode(errors="replace") + f"\ntimeout after {timeout:.0f} s\n"
        with open(os.path.join(self.log_dir, f"{name}.log"), "a") as f:
            f.write(out)
        return rc, out

    def start_bridge(self, name: str) -> None:
        apps = glob.glob(os.path.join(REPO_ROOT, "examples", "flexiv_*_bridge_app.py"))
        self.bridge_log = os.path.join(self.log_dir, f"{name}.log")
        with open(self.bridge_log, "w") as log:
            self.bridge = subprocess.Popen(self.python + [apps[0], "--config", self.args.config, *self.args.bridge_arg],
                                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop_bridge(self) -> None:
        if not self.bridge:
            return
        try:
            os.killpg(self.bridge.pid, signal.SIGINT)
            self.bridge.wait(timeout=60)
        except subprocess.TimeoutExpired:
            os.killpg(self.bridge.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self.bridge = None

    def bridge_text(self) -> str:
        with open(self.bridge_log, errors="replace") as f:
            return f.read()

    def wait_for(self, pattern, timeout: float) -> tuple[bool, str]:
        """Waits for a bridge log line; returns whether it came, and how long it took or why not."""
        start = time.time()
        while time.time() - start < timeout:
            found = pattern(self.bridge_text()) if callable(pattern) else pattern in self.bridge_text()
            if found:
                return True, f"{time.time() - start:.0f} s"
            if self.bridge.poll() is not None:
                return False, f"the bridge app exited with code {self.bridge.returncode}"
            time.sleep(1)
        return False, f"timeout after {timeout:.0f} s"

    # --- steps ---------------------------------------------------------------------------------
    def connect(self) -> bool:
        rc, out = self.run("connect", [os.path.join(TOOLS, "check_sim_plugin_connection.py"), *self.serials,
                                       "--timeout", "20"], 120)
        if rc == 0:
            self.step("connect", "PASS", f"the plugin found {', '.join(self.serials)}")
            return True
        hints = [line.strip() for line in out.splitlines() if re.search(r"FAIL|route|hint", line)][:3]
        self.step("connect", "FAIL", " ".join(hints) or "see connect.log")
        return False

    def bridge_connect(self, step: str, log: str, timeout: float) -> bool:
        self.start_bridge(log)
        start = time.time()
        for serial in self.serials:
            name = serial.replace(" ", "").replace("-", "_")  # as the bridge app names a robot
            ok, why = self.wait_for(CONNECTED.format(name), timeout - (time.time() - start))
            if not ok:
                self.step(step, "FAIL", f"{serial}: {why}; see {log}.log")
                return False
        self.step(step, "PASS", f"connected in {time.time() - start:.0f} s")
        return True

    def calibration(self) -> None:
        def done(text):
            return CALIBRATED in text or NOT_CALIBRATED in text or CALIBRATION_FAILED.search(text)
        ok, why = self.wait_for(done, CALIBRATION_TIMEOUT_S)
        text = self.bridge_text()
        if not ok:
            if CALIBRATION_STARTED in text:
                self.step("calibration", "FAIL", f"no calibration result: {why}")
            else:
                self.step("calibration", "WARN", "the bridge app doesn't calibrate this robot")
        elif CALIBRATED in text:
            self.step("calibration", "PASS", re.search(r"Calibrated robot.*", text).group(0))
        elif re.search(r"is not calibrated.*not supported", text):
            self.step("calibration", "WARN", re.search(r"is not calibrated.*", text).group(0)[:200])
        else:
            match = CALIBRATION_FAILED.search(text) or re.search(r"is not calibrated.*", text)
            self.step("calibration", "FAIL", match.group(0))

    def fault_check(self, step: str) -> None:
        """Reads each controller's fault, never clears it, so a fault the bridge caused is not hidden."""
        faults, unread = [], []
        for serial in self.serials:
            rc, out = self.run(step, ["-c", "import sys, flexivrdk; r = flexivrdk.Robot(sys.argv[1]); "
                                            "print('FAULT' if r.fault() else 'NO_FAULT')", serial], 60)
            lines = out.split()
            if "FAULT" in lines:
                faults.append(serial)
            elif "NO_FAULT" not in lines:
                unread.append(serial)
        if unread:
            self.step(step, "FAIL", f"can't read the fault state of {', '.join(unread)} through RDK "
                                    f"(Remote Mode on?); see {step}.log")
        elif faults:
            self.step(step, "FAIL", f"{', '.join(faults)} in fault; Elements Studio's log has the reason")
        else:
            self.step(step, "PASS", "no controller fault")

    def swing(self, step: str, cycles: int) -> None:
        """Swings every controller's arms at once."""
        before = self.bridge_text()
        start = time.time()
        procs = []
        for i, serial in enumerate(self.serials):
            log = open(os.path.join(self.log_dir, f"{step}_{i}.log"), "w")
            procs.append((serial, log, subprocess.Popen(
                self.python + [os.path.join(TOOLS, "rdk", "joint_swing.py"), serial, "--cycles", str(cycles),
                               "--amplitude", str(self.args.amplitude)], stdout=log, stderr=subprocess.STDOUT)))
        problems = []
        for serial, log, proc in procs:
            try:
                rc = proc.wait(timeout=60 + cycles * 40)
            except subprocess.TimeoutExpired:
                proc.kill()
                rc = 124
            log.close()
            with open(log.name, errors="replace") as f:
                out = f.read()
            if "trying to clear" in out:
                problems.append(f"{serial} was in fault when the swing started")
            elif rc != 0:
                last = [line for line in out.splitlines() if line.strip()][-1:] or [""]
                problems.append(f"{serial} exit {rc}: {last[0]}")
        after = self.bridge_text()[len(before):]
        disconnects, missed = after.count(DISCONNECTED), after.count(MISSED)
        if not problems and not disconnects:
            self.step(step, "PASS", f"{cycles} swings of {self.args.amplitude:g} deg in {time.time() - start:.0f} s, "
                                    f"{missed} missed messages")
        else:
            self.step(step, "FAIL", "; ".join(problems + [f"after {time.time() - start:.0f} s, {disconnects} "
                                                          f"disconnects, {missed} missed"]))

    def rdk_tool(self, step: str, command: list[str], timeout: float) -> None:
        """A tool that prints a last line RESULT PASS/FAIL/SKIP: ...; a SKIP leaves the step out."""
        before = self.bridge_text().count(DISCONNECTED)
        rc, out = self.run(step, command, timeout)
        results = re.findall(r"RESULT.*", out)
        result = results[-1] if results else ""
        if result.startswith("RESULT SKIP"):
            return
        if rc == 0 and self.bridge_text().count(DISCONNECTED) == before:
            self.step(step, "PASS", result.removeprefix("RESULT PASS: "))
        else:
            last = [line for line in out.splitlines() if line.strip()][-1:] or [""]
            self.step(step, "FAIL", f"exit {rc}: {result or last[0]}")

    def contact(self) -> None:
        command = [os.path.join(TOOLS, "rdk", "contact_force_check.py"), self.serials[0]]
        if self.args.surface_z:
            command += ["--surface-z", str(self.args.surface_z)]
        self.rdk_tool("contact", command, 180)

    def stream(self) -> None:
        self.rdk_tool("stream", [os.path.join(TOOLS, "rdk", "stream_check.py"), *self.serials], 120)

    def run_all(self) -> int:
        if not self.connect():
            return 1
        try:
            if not self.bridge_connect("bridge_connect", "bridge_1", CONNECT_TIMEOUT_S):
                return 1
            self.calibration()
            time.sleep(SETTLE_S)
            self.fault_check("fault_after_settle")
            self.swing("swing", self.args.cycles)
            if not self.args.no_contact:
                self.contact()
            self.stream()
            if not self.args.no_reconnect:
                # The swing ends once every arm is within 0.5 deg of home, while its MoveJ still finishes;
                # stopping physics mid-motion faults the controller when physics returns
                time.sleep(5)
                self.stop_bridge()
                time.sleep(5)
                if self.bridge_connect("reconnect", "bridge_2", RECONNECT_TIMEOUT_S):
                    time.sleep(SETTLE_S)
                    self.fault_check("fault_after_reconnect")
                    self.swing("swing_after_reconnect", 1)
        finally:
            if self.args.keep_bridge and self.bridge and self.bridge.poll() is None:
                print(f"The bridge app keeps running, process group {self.bridge.pid}; "
                      f"stop it with: kill -INT -- -{self.bridge.pid}", flush=True)
            else:
                self.stop_bridge()
        return 1 if self.failed() else 0


def config_serials(path: str) -> list[str]:
    """The serial numbers of every robot of a bridge config, each controller's of a robot of several."""
    with open(path) as f:
        config = yaml.safe_load(f)
    serials = []
    for robot in config.get("robots") or []:
        if robot.get("controllers"):
            serials += [c["serial_number"] for c in robot["controllers"]]
        elif robot.get("serial_number"):
            serials.append(robot["serial_number"])
    return serials


def main() -> int:
    parser = argparse.ArgumentParser(description="Check a whole setup end to end: Elements Studio, "
                                     "flexivsimplugin, the bridge app, the simulator and flexivrdk.")
    parser.add_argument("--config", required=True, help="the bridge app's config, which names the robots")
    parser.add_argument("--cycles", type=int, default=3, help="swing cycles (default 3)")
    parser.add_argument("--amplitude", type=float, default=6, help="swing amplitude [deg] (default 6)")
    parser.add_argument("--no-contact", action="store_true", help="skip the contact check: the flange can't reach "
                        "the ground, and no table stands in for it")
    parser.add_argument("--surface-z", type=float, default=0.0,
                        help="the height [m] of the surface the contact check presses on (default 0, the ground)")
    parser.add_argument("--no-reconnect", action="store_true", help="skip restarting the bridge app")
    parser.add_argument("--keep-bridge", action="store_true", help="leave the bridge app running after the checks")
    parser.add_argument("--bridge-arg", action="append", default=[],
                        help="an option to start the bridge app with, e.g. --bridge-arg=--headless (repeatable)")
    parser.add_argument("--python", nargs="+", help="the command that runs the bridge app and the tools "
                        "(default: the Python running this)")
    parser.add_argument("--log-dir", help="where to write the logs (default: a new temporary folder)")
    parser.add_argument("--results", help="also append the result lines to this file")
    args = parser.parse_args()

    serials = config_serials(args.config)
    if not serials:
        sys.exit(f"{args.config} names no robot serial number")
    log_dir = args.log_dir or tempfile.mkdtemp(prefix="check_setup_")
    os.makedirs(log_dir, exist_ok=True)
    print(f"Checking {', '.join(serials)}; logs in {log_dir}", flush=True)
    return Checker(args, serials, log_dir).run_all()


if __name__ == "__main__":
    sys.exit(main())
