# Copyright (c) 2026, Flexiv Ltd. All rights reserved.
#
# Lula motion generation config of the Flexiv Rizon 4, for the RMPflow controller
# and the kinematics solver: the Rizon 4's URDF from flexiv_sim_assets, the assets/
# submodule, and the RMPflow configs shipped in this package's rmpflow/.

import os

# This file is <repo>/flexiv_isaac/motion_config.py
_REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_CONFIG_DIR = os.path.join(_REPO_DIR, "flexiv_isaac", "rmpflow")

URDF_PATH = os.path.join(_REPO_DIR, "assets", "urdf", "Rizon-4.urdf")
ROBOT_DESCRIPTION_PATH = os.path.join(_CONFIG_DIR, "rizon_4_robot_description.yaml")
RMPFLOW_CONFIG_PATH = os.path.join(_CONFIG_DIR, "rizon_4_rmpflow_config.yaml")
END_EFFECTOR_FRAME = "flange"
