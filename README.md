# smm_controllers

## Overview

A ROS 2 control package providing custom effort-based controllers for **Serial Metamorphic Manipulators (SMMs)**.

The package supports joint-space and Cartesian (operational-space) control of synthesized SMM anatomies using runtime-generated model data. The controller implementation is designed to accommodate variable numbers of active joints, without hardcoding the joint names of an individual anatomy.

The research objective is to develop and evaluate controllers that maintain reliable performance across different synthesized SMM anatomies, with a common controller parameter set wherever possible.

## Implemented controllers and validation status

| Controller | Space | Launch selector (`controller_type`) | Status | Documentation |
|---|---|---|---|---|
| Joint PD Effort Controller | Joint | `joint_pd_effort` | Implemented | [Joint PD Effort](#1-joint-pd-effort-controller) |
| Joint PD + Gravity Controller | Joint | `pd_gravity` | Implemented | [PD + Gravity](#2-joint-pd--gravity-controller) |
| Inverse-Dynamics Joint-Space Controller | Joint | `joint_inverse_dynamics` | Implemented | [Joint Inverse Dynamics](#3-inverse-dynamics-joint-space-controller) |
| Robust Impedance Controller (RIC-R6) | Cartesian | `cartesian_robust_impedance` | Implemented; compliant-contact simulation tested | [RIC task guide](https://github.com/StravopodisNikos/smm_gazebo_sim/blob/ros2/tasks/doc/ric_r6/README.md) |
| Robust Adaptive Controller (RAC) | Cartesian | `cartesian_robust_adaptive_inv_dyn` | Implemented; free-motion simulation tested, including adaptive trajectory mode | [RAC task guide](https://github.com/StravopodisNikos/smm_gazebo_sim/blob/ros2/tasks/doc/rac/README.md) |

RIC and RAC have completed the current simulation implementation and validation milestones. Validation has been performed on selected synthesized 3-DOF anatomies. These results do not imply hardware validation, guaranteed performance for all anatomies, or certification for human-contact tasks.

Further controller development and comparative evaluation remain ongoing, including adaptive robust impedance control.

---

## Integration with the SMM framework

| Package | Role |
|---|---|
| `smm_synthesis` | Generates the SMM anatomy, URDF/Xacro model, active joint list and runtime YAML data |
| `smm_screws` | Provides screw-theory-based kinematics and dynamics |
| [`smm_gazebo_sim`](https://github.com/StravopodisNikos/smm_gazebo_sim) | Spawns the synthesized SMM in Gazebo, loads controller plugins and provides simulation tasks |
| `smm_controllers` | Provides custom `ros2_control` controller plugins |
| `smm_metrics` | Provides kinematic and dynamic performance metrics |
| `smm_viz_tools` | Provides RViz visualization utilities, including ellipsoids and TCP path markers |

## Main scope

The package provides a reusable control layer for SMM robots with:

- runtime DOF and active-joint loading;
- effort-based hardware command interfaces;
- runtime model-based kinematics and dynamics;
- joint-space reference and trajectory execution;
- Cartesian position tracking and streamed trajectory references;
- robust and adaptive control;
- compliant interaction through the RIC simulation workflow;
- controller state, error and command diagnostics;
- Gazebo and RViz integration;
- reproducible multi-anatomy benchmarking through `smm_gazebo_sim`.

## Runtime data

SMMs can change their structure and active anatomy. Joint names and model data are loaded from synthesis-generated YAML files, normally located at:

```text
~/ros2_ws/src/smm_class_pkgs/smm_data/synthesis/yaml
```

**Architecture rule:** change the anatomy parameters in the source configuration of `smm_synthesis`, then regenerate the model through the synthesis pipeline. Do not manually edit the generated files in `smm_data`.

Controller defaults are defined in:

```text
config/controller_defaults.yaml
```

Verify that the launch is actually using the intended defaults file and that the generated configuration agrees with the runtime parameters. Changing the source YAML does not automatically reconfigure an already running controller.

---

## Core API

Controllers are implemented as `ros2_control` plugins and are loaded by the controller manager.

Standard lifecycle and update functions include:

- `on_init()`
- `on_configure()`
- `on_activate()`
- `on_deactivate()`
- `update()`

The standard resource-interface functions are:

- `command_interface_configuration()`
- `state_interface_configuration()`

The controllers request joint effort command interfaces and position/velocity state interfaces. Actual effort commands are written to the claimed hardware interfaces; the ROS topics used for diagnostics do not themselves command the hardware.

## Shared controller helper functions

Generic helper functions are located in:

```text
include/smm_controllers/core/smm_controller_utils.hpp
src/core/smm_controller_utils.cpp
```

Current shared helper functions:

- `make_interface_names()`
- `write_vector_to_command_interfaces()`
- `fill_joint_error_state_msg()`
- `publish_scalar_error_topics()`

Trajectory-related helper functions are located in:

```text
include/smm_controllers/core/trajectory_operation_utils.hpp
src/core/trajectory_operation_utils.cpp
```

Current interpolation modes:

- `sync_cubic`
- `cubic_hermite`

## ROS 2 command and state interfaces

### Joint-space controllers

| Topic | Message type | Purpose |
|---|---|---|
| `/smm_joint_controller/reference` | `trajectory_msgs/msg/JointTrajectory` | Incoming joint reference |
| `/smm_joint_controller/desired_joint_state` | `sensor_msgs/msg/JointState` | Desired joint-state telemetry |
| `/smm_joint_controller/error_state` | `sensor_msgs/msg/JointState` | Joint error/debug telemetry |

For `JointPDEffortController` and `PDGravityController`, only the first trajectory point is currently used as a single desired joint state.

For `InverseDynamicsJointController`, both single-point commands and multi-point trajectories are supported.

### Cartesian controllers

The Cartesian controller instance is normally named `smm_cartesian_controller`.

RIC and RAC use controller-specific Cartesian command contracts. In particular, RAC's continuous trajectory update separates its command inputs from its desired-state telemetry.

| Topic | Message type | Use |
|---|---|---|
| `/smm_cartesian_controller/desired_cartesian_pose` | `geometry_msgs/msg/PoseStamped` | RAC stationary pose command |
| `/smm_cartesian_controller/desired_cartesian_trajectory` | `trajectory_msgs/msg/MultiDOFJointTrajectory` | RAC streamed pose, velocity and acceleration reference |
| `/smm_cartesian_controller/applied_cartesian_setpoint` | `trajectory_msgs/msg/MultiDOFJointTrajectory` | RAC applied-reference feedback |
| `/smm_cartesian_controller/desired_cartesian_state` | `geometry_msgs/msg/PoseStamped` | Desired-state telemetry; also the command endpoint in the existing RIC task |
| `/smm_cartesian_controller/current_cartesian_state` | `geometry_msgs/msg/PoseStamped` | Current Cartesian state |
| `/smm_cartesian_controller/commanded_torque` | `sensor_msgs/msg/JointState` | Final effort command diagnostics |
| `/smm_cartesian_controller/jacobian_condition` | `std_msgs/msg/Float64` | Conditioning diagnostics |

**RAC:** use the dedicated pose or trajectory command topic, not `desired_cartesian_state`, to send references.

The applied-reference topic permits the task to verify the reference actually consumed by RAC. The implementation uses a synchronized latest-reference buffer, checks streamed timestamps, and holds the last applied pose with zero desired derivatives if the trajectory stream expires. This behavior is not an emergency stop.

Additional controller-specific error states, intermediate command values and adaptive diagnostics are described in the controller guides. Actual topic availability depends on the selected plugin and publication parameters.

---

## SMM model adapters

### SmmDynamicsAdapter

The `SmmDynamicsAdapter` bridges the controller plugins and the SMM dynamic model implemented in `smm_screws`.

Main responsibilities:

- load the runtime robot model from synthesis-generated YAML files;
- initialize the SMM screw-theory context;
- provide access to joint-space and, where required by the Cartesian controllers, operational-space dynamics;
- hide internal model representation details from controller plugins;
- support reuse of the dynamics implementation across different controllers and anatomies.

The adapter is used by the model-based joint controllers and the RIC/RAC Cartesian implementations.

#### API summary

| Function | Description |
|---|---|
| `initialize()` | Loads runtime YAML model and initializes the dynamics context |
| `dof()` | Returns the active model degrees of freedom |
| `computeGravity()` | Computes the joint-space gravity torque vector |
| `computeJointDynamics()` | Computes joint-space mass matrix, Coriolis terms and gravity vector |
| `computeNonredundantOperationalDynamics()` | Provides the Cartesian operational-space quantities required by the nonredundant controller implementations |
| `parseRepresentation()` | Converts representation string to dynamics representation enum |
| `createRobotFromYaml()` | Builds the SMM robot model from runtime YAML files |
| `countPseudojointsFromAssembly()` | Counts valid pseudojoints from the assembly YAML file |

#### Internal data

| Member | Description |
|---|---|
| `robot_context_ndof_` | Owns the runtime SMM robot context |
| `dof_` | Stores the active robot degrees of freedom |
| `gravity_representation_` | Stores the selected dynamics representation |
| `q_float_` | Float copy of joint positions for `smm_screws` |
| `qdot_float_` | Float copy of joint velocities for `smm_screws` |
| `qddot_zero_` | Zero acceleration vector for gravity/dynamics calls |
| `dynamics_representation_str_` | Stores the selected representation as text |
| `body_frame_selection_str_` | Stores the selected body-frame convention |

### SmmKinematicsAdapter

The Cartesian controllers also use `SmmKinematicsAdapter` to initialize the synthesized kinematic model, compute the live Cartesian state and obtain the Jacobian data used internally and for diagnostics.

Both adapters are initialized during controller configuration with the runtime data associated with the current synthesized anatomy.

---

## Implemented controllers

### 1. Joint PD Effort Controller

A basic effort-based joint-space proportional-derivative controller used as an initial validation controller.

#### Plugin

```text
smm_controllers/JointPDEffortController
```

#### Default YAML parameters

```yaml
joint_pd_effort:
  kp: 80.0
  kd: 10.0
  hold_initial_position: true
  q_des: []
  qdot_des: []
  publish_error_state: true
```

- `kp`: proportional gain (assigned to all joints in this example).
- `kd`: derivative gain (assigned to all joints in this example).
- `hold_initial_position`: captures current joint positions as the initial reference when enabled.
- `q_des`: optional desired joint positions.
- `qdot_des`: optional desired joint velocities.
- `publish_error_state`: enables debug/error topics.

### 2. Joint PD + Gravity Controller

Extends the joint-space PD controller using model-based gravity compensation through `smm_screws`.

#### Plugin

```text
smm_controllers/PDGravityController
```

#### Adapter use

```cpp
dynamics_adapter_.computeJointDynamics(
  q_,
  qdot_,
  mass_matrix_,
  coriolis_matrix_,
  gravity_);
```

Both model-based joint controllers initialize their dynamics adapter during `on_configure()`.

`PDGravityController`:

```cpp
dynamics_adapter_.initialize(dynamics_data_dir_, gravity_representation_);
```

`InverseDynamicsJointController`:

```cpp
dynamics_adapter_.initialize(dynamics_data_dir_, dynamics_representation_);
```

#### How to test

Terminal 1:

```bash
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  controller_type:=pd_gravity \
  start_rqt_plot:=false
```

Terminal 2:

```bash
ROOT="$HOME/ros2_ws/src/smm_class_pkgs"

ros2 run smm_controllers send_joint_goal_error_fdbk.py \
  --active-joint-names-yaml "$ROOT/smm_data/synthesis/yaml/active_joint_names.yaml" \
  --goal-yaml "$ROOT/smm_control/smm_controllers/config/manual_commands/joint_goal_6dof.yaml" \
  --goal small_joint2_test \
  --topic /smm_joint_controller/reference \
  --controller-name smm_joint_controller \
  --publish-rate-hz 5.0 \
  --publish-duration-sec 5.0 \
  --error-tolerance 0.001 \
  --stable-time-sec 1.0 \
  --timeout-sec 8.0
```

Use a goal YAML that matches the synthesized joint list.

### 3. Inverse-Dynamics Joint-Space Controller

#### Plugin

```text
smm_controllers/InverseDynamicsJointController
```

Main implementation points:

- reads position and velocity state interfaces;
- supports hold, single-point and trajectory reference modes;
- samples multi-point joint trajectories;
- computes the stabilized acceleration reference;
- obtains joint-space dynamics quantities through `SmmDynamicsAdapter`;
- writes effort commands to the hardware interfaces;
- publishes error and command diagnostics.

Supported modes:

```text
HOLD
SINGLE_POINT
TRAJECTORY
```

#### ROS 2 controller API

| Function | Description |
|---|---|
| `command_interface_configuration()` | Declares required effort command interfaces |
| `state_interface_configuration()` | Declares required position and velocity state interfaces |
| `on_init()` | Declares controller parameters and default values |
| `on_configure()` | Loads parameters, initializes buffers, publishers, subscriber and dynamics adapter |
| `on_activate()` | Validates interfaces and optionally captures the initial joint position |
| `update()` | Executes the recurring controller update |
| `referenceCallback()` | Receives and buffers incoming JointTrajectory commands |
| `processReferenceCommandIfAvailable()` | Reads buffered commands and updates controller reference mode |
| `acceptSinglePointCommand()` | Accepts a one-point joint reference |
| `startTrajectoryCommand()` | Starts a multi-point trajectory |
| `sampleActiveTrajectory()` | Samples the active trajectory and updates desired states |
| `validateTrajectoryMessage()` | Checks reference size and timing consistency |
| `readStateInterfaces()` | Reads current joint positions and velocities |
| `computeInverseDynamicsCommand()` | Computes inverse-dynamics effort commands |
| `publishDebugState()` | Publishes joint error and command diagnostics |
| `writeCommandInterfaces()` | Writes computed efforts to hardware command interfaces |

#### How to test

```bash
ros2 launch smm_gazebo_sim spawn_smm_gazebo_control.launch.py \
  controller_type:=joint_inverse_dynamics \
  start_rqt_plot:=false
```

In a separate sourced terminal, use the goal-with-plot launch or send a trajectory:

```bash
ros2 launch smm_controllers send_joint_goal_with_plot.launch.py
```

```bash
ROOT="$HOME/ros2_ws/src/smm_class_pkgs"

ros2 run smm_controllers send_joint_trajectory.py \
  --active-joint-names-yaml "$ROOT/smm_data/synthesis/yaml/active_joint_names.yaml" \
  --trajectory-yaml "$ROOT/smm_control/smm_controllers/config/manual_commands/joint_trajectory_6dof.yaml" \
  --trajectory joint2_cubic_test \
  --publish-count 1
```

### 4. Robust Impedance Controller (RIC-R6)

**Status:** Implemented and tested in Gazebo using compliant-contact experiments on selected 3-DOF SMM anatomies.

#### Plugin and launch selector

```text
smm_controllers/CartesianRobustImpedanceController
controller_type:=cartesian_robust_impedance
```

Main implementation features:

- Cartesian robust impedance control with model-based compensation;
- runtime initialization from synthesized kinematic and dynamic data;
- effort and velocity-output limits;
- Jacobian conditioning diagnostics;
- Cartesian tracking, wrench and commanded-effort telemetry;
- conditional/throttled diagnostics for effort saturation.

#### Compliant massage benchmark

The RIC-R6 workflow demonstrates tangential Cartesian tracking while regulating the contact-normal force against a simplified compliant ellipsoidal surface.

The benchmark includes:

- automatic task placement and sampled inverse-kinematics/collision screening;
- compliant environment contact;
- simulated K3D40 force/torque sensing and payload gravity compensation;
- closed-loop normal-force regulation by an outer displacement-reference loop;
- contact acquisition, stationary force regulation, tangential stroke, release and return;
- force-dependent recovery and bounded path progress;
- real-time kinematic and dynamic manipulability visualization;
- timestamped execution results and model provenance.

The validated benchmark uses the simulated sensor feedback in the **outer force regulator**; direct external-wrench feedback into the inner RIC controller is disabled in this configuration (`use_external_wrench: false`). The force is not simply inferred from the impedance model.

Successful simulation tests include normal-force targets of 2 N and up to 5 N under the tested configurations. The compliant environment is a simplified simulation model, not a validated human-tissue model.

#### Example: automated simulation launch

First configure the desired anatomy in `smm_synthesis`. Then, in a sourced terminal:

```bash
ros2 launch smm_gazebo_sim smm_massage_anatomy.launch.py \
  anatomy:=C \
  run_synthesis:=true \
  path_mode:=adaptive \
  normal_force:=2.0 \
  stroke_duration:=20.0 \
  prepare_only:=true
```

This example requests offline preparation only rather than spawning and executing the task. Use the detailed guide to select a feasible task placement, verify the prepared model and enable execution once screening and startup checks pass.

**Full implementation and execution guide: [RIC-R6 — SMM compliant massage task](https://github.com/StravopodisNikos/smm_gazebo_sim/blob/ros2/tasks/doc/ric_r6/README.md).**

### 5. Robust Adaptive Controller (RAC)

**Status:** Implemented and tested in Gazebo on selected synthesized 3-DOF anatomies, including successful continuous trajectory tracking with adaptation enabled.

#### Plugin and launch selector

```text
smm_controllers/CartesianRobustAdaptiveInvDynController
controller_type:=cartesian_robust_adaptive_inv_dyn
```

Main implementation features:

- Cartesian robust inverse-dynamics control;
- configurable adaptive compensation, including bounded adaptive state and leakage;
- an `adaptive_enabled` configuration switch for matched adaptive-on/off experiments;
- separate pose and trajectory command inputs;
- streamed position/orientation, velocity and acceleration references using the standard MultiDOFJointTrajectory message;
- synchronized latest-reference handoff from ROS callbacks to the controller update loop;
- timestamp validation, stream expiry and applied-reference feedback;
- effort and velocity-output limits;
- adaptive-state, robust-command and Cartesian tracking diagnostics.

#### Free-motion benchmark

The RAC benchmark executes a rectangular Cartesian TCP trajectory in the world XY plane at constant Z. It is designed to assess tracking across synthesized anatomies without contact, with fixed controller parameters during a comparison campaign.

The task scripts perform:

- search for feasible task placement and initial joint configuration;
- offline trajectory, collision and conditioning screening;
- live state and synchronized telemetry checks;
- approach, rectangle execution and return where required by the screened plan;
- measurement of Cartesian tracking, controller diagnostics and commanded effort;
- timestamped results and trajectory plots, alongside RViz visualization.

A successful continuous-reference test was completed using Anatomy C with adaptation enabled, a 50 mm square, 20 simulation seconds per side and the package-local world configured with a real-time factor of 0.75. Earlier baseline and new-anatomy benchmarks were also completed; these are individual simulation experiments rather than proof of anatomy-independent performance.

#### Example: spawn controller

Change the source synthesis parameters to the desired anatomy and select its previously screened initial joint configuration. For the tested Anatomy C configuration:

```bash
ROOT="$HOME/ros2_ws/src/smm_class_pkgs"
CTRL="$ROOT/smm_control/smm_controllers"
SIM="$ROOT/smm_control/smm_gazebo_sim"

ros2 launch smm_gazebo_sim spawn_smm_gazebo_control_with_rviz.launch.py \
  controller_type:=cartesian_robust_adaptive_inv_dyn \
  controller_defaults_yaml:="$CTRL/config/controller_defaults.yaml" \
  run_synthesis:=true \
  data_dir:="$ROOT/smm_data/synthesis/yaml" \
  xacro_path:=urdf/3dof/smm_structure_anatomy_assembly_3dof.xacro \
  world:="$SIM/worlds/smm_empty_world_rtf075.sdf" \
  initial_joint_positions:='[0.0,0.0,-0.6]' \
  activate_controller:=true \
  start_k3d40_force_pipeline:=false \
  start_rqt_plot:=false
```

Set `adaptive_enabled: true` in the actual defaults used by the launch before spawning for the adaptive-on experiment. Confirm the effective parameter:

```bash
ros2 param get /smm_cartesian_controller adaptive_enabled
```

#### Example: continuous Cartesian trajectory

In a second sourced terminal:

```bash
SIM="$HOME/ros2_ws/src/smm_class_pkgs/smm_control/smm_gazebo_sim"
cd "$SIM/tasks/free_motion"

python3 cartesian_rectangle_benchmark.py \
  --anatomy C \
  --adaptive on \
  --world "$SIM/worlds/smm_empty_world_rtf075.sdf" \
  --side 0.05 \
  --side-duration 20.0 \
  --direction np \
  --reference-mode trajectory \
  --search-seeds 124 \
  --seed-step 0.3 \
  --plot
```

The example is preflight-only. After successful screening and verification of stable live state, repeat with `--execute` to run the task. Replan whenever the anatomy, task geometry, world or starting configuration changes.

**Full implementation and execution guide: [RAC — Robust adaptive Cartesian inverse dynamics](https://github.com/StravopodisNikos/smm_gazebo_sim/tree/master/tasks/doc/rac/README.md).**

---

## Build and verify

The current development environment uses ROS 2 Kilted.

```bash
cd ~/ros2_ws
source /opt/ros/kilted/setup.bash
colcon build --packages-select smm_controllers smm_gazebo_sim
source install/setup.bash
```

The controller library, plugin-description XML and necessary ROS message dependencies must be built and installed consistently. In particular, RAC's continuous-reference interface requires `trajectory_msgs`.

After launching a simulation, check controller activation and effective configuration:

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 param get /controller_manager update_rate
ros2 param dump /smm_cartesian_controller
```

For RAC, additional useful checks are:

```bash
ros2 topic info /smm_cartesian_controller/desired_cartesian_trajectory -v
ros2 topic echo /smm_cartesian_controller/applied_cartesian_setpoint --once
ros2 topic echo /smm_cartesian_controller/adaptive_rho --once
```

## Documentation and reproducibility

Detailed task implementation guides are maintained in the simulation repository so the instructions remain alongside the corresponding launch files, worlds and benchmark scripts.

- [RIC-R6 compliant massage task — README](https://github.com/StravopodisNikos/smm_gazebo_sim/blob/ros2/tasks/doc/ric_r6/README.md)
- [RAC free-motion benchmark — README](https://github.com/StravopodisNikos/smm_gazebo_sim/blob/ros2/tasks/doc/rac/README.md)

Mathematical formulations and detailed ROS 2 software architecture reports are maintained separately in the SMM technical reports project.

For multi-anatomy comparisons, retain the synthesis inputs, generated model snapshots, effective controller parameter dump, task settings, simulation configuration, run logs and relevant Git revisions. The anatomy label used by the benchmark is an experiment identifier, not a synthesis-configuration selector.

> **Simulation scope:** Offline screening and runtime guards are not emergency stops. On a runtime abort, stop/pause Gazebo as needed; the active effort controller may still hold its last reference. Physical robot and human-contact validation are outside the scope of the current simulation results.
