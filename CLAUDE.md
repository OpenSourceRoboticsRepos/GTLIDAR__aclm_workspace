# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

ACLM / ADMM-CLM (IROS 2026): OCS2-based MPC for cooperative cargo transport by 2, 3 or 4 Unitree B1
quadrupeds with Z1 arms. Two formulations of the same optimal control problem:

- **Centralized** — one multiple-shooting SQP (OCS2 `SqpSolver`) over the stacked state
  (`n*24` robot states + 12 cargo states). Node `MultiRobotDummyMpcNode`, task files `config/info/<n>_quadruped_w_cargo.info`.
- **ADMM distributed** — consensus ADMM (`ConsensusADMMSolver`, `alternating_base/`): one cargo subproblem +
  one per robot, each an SQP, coupled by consensus constraints on the handle poses; `max_iter 2` ADMM
  iterations x `sqpIteration 1` per MPC cycle, primal tolerance 5e-3, parallel subproblem updates. Node
  `MultiRobotDummyConsensusMpcNode`, task files `*_admm.info`.

Everything runs as a **model-rollout ("dummy") simulation** (OCS2 `MRT_ROS_Dummy_Loop`), not Gazebo. Perceptive
scenarios additionally run elevation_mapping + convex_plane_decomposition from PLY point clouds in
`assets/terrain/point_cloud/`.

## Layout

```
src/ocs2_multi_robot/   main package: launch/, config/info/*.info (task + solver settings), config/yaml/,
                        src/ (MPC nodes, dummy MRT node, target publisher, alternating_base/ = ADMM),
                        third_party/qpOASES, assets/robot (URDFs), assets/terrain (PLY), script/ (residual plots)
src/ocs2_quadruped/     gait schedule / keyboard gait publisher, quadruped helpers
src/ocs2, src/ocs2_robotic_assets, src/mapping_third_party   git submodules (run `git submodule update --init --recursive`)
```

State layout (`common/Types.h`): robot r at `r*24` (`[x y z, v(3), yaw pitch roll, w(3), 12 joints]`),
cargo at `n*24` (`[x y z, v(3), yaw pitch roll, w(3)]`).

ROS interface (robotName `legged_robot`): `/legged_robot_mpc_observation`, `/legged_robot_mpc_target`,
`/legged_robot_mpc_mode_schedule` (gait; trot = modes [9,6], event times [0,0.4,0.8]),
`/move_base_simple/goal` (cargo goal, frame `odom`), `/cmd_vel`, service `/load_waypoint_trajectory`.
With `mpc.debugPrint true` every MPC cycle prints `### MPC_ROS Benchmarking ... Latest : X [ms]`;
on shutdown the ADMM solver prints an ADMM benchmarking summary and (if `alternating.logMpcResiduals true`)
writes the per-solve primal residual history to `mpcResidualLogPath`.

## Build / run (native)

ROS Noetic, catkin_tools, Eigen 3.3.7 exactly:
```bash
catkin init && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release
catkin build ocs2_multi_robot --jobs 3 --parallel-packages 1
source devel/setup.bash
roslaunch ocs2_multi_robot two_quadruped_dummy_admm.launch      # needs RViz + gnome-terminal (gait keyboard)
```
First start of each node generates CppADCodeGen libraries in `src/ocs2_multi_robot/auto_generated/`.

## Docker

- Upstream: `Dockerfile` + `compose.yaml` (builds `aclm:noetic` from `osrf/ros:noetic-desktop-full`, catkin build inside);
  prebuilt `pengyuanshu/aclm:noetic-v1` whose sources match this checkout.
- Replication (headless, CPU): `docker/Dockerfile.demo` layered on the prebuilt (or upstream-built) image:
  ```bash
  docker pull pengyuanshu/aclm:noetic-v1
  docker build -f docker/Dockerfile.demo -t osrr/gtlidar__aclm_workspace:demo .
  docker run --rm --cpus=3 --name osrr_aclm -e ROS_DOMAIN_ID=282 osrr/gtlidar__aclm_workspace:demo
  ```
  `docker/demo/run_demo.bash` runs the 6 flat scenarios (2/3/4 robots x centralized/ADMM) through
  `run_scenario.bash` (headless copy of the upstream launch without RViz/GaitCommandNode, roscore on port
  `ROS_PORT`=11582) and `scenario_monitor.py` (publishes trot + a goal 1 m ahead, records tracking /
  formation errors). Prints a table, speedups and `[demo] RESULT: PASS|FAIL`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/gtlidar__aclm_workspace:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/gtlidar__aclm_workspace:demo osrr/gtlidar__aclm_workspace:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
