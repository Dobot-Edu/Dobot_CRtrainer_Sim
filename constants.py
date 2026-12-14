"""Single source of truth for the CR5_Sim launcher.

Edit the values in this file, then run ``source ./activate_sim.sh`` on Linux.
Paths are relative to the repository root unless they are absolute.
"""

usd = "assets/robot/cr5a_ag95/usd/cr5a_ag95.usd"

# "cr5a_master" for the physical master hand, or "keyboard" for keyboard input.
teleop_mode = "keyboard"

# Set True to export HDF5 demonstrations.
save_mode = True

# Tasks: only_robot, pick_orange, grasp_tube, sort_package, sort_parts, assemble_nut, tea_set
task = "sort_parts"

# Stable 5090 baseline.  Change only for an intentional CUDA re-test.
device = "cuda"
num_envs = 1
enable_cameras = True

# Used only when save_mode is True.
dataset_file = f"datasets/{task}/teleop.hdf5" if task != "only_robot" else "datasets/cr5a_teleop.hdf5"

# "per_episode" writes one task-name-plus-index HDF5 per R/N boundary.
# "single_file" keeps the legacy /data/demo_0, demo_1, ... layout.
dataset_layout = "per_episode"
