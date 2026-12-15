# 2025-tfg-diego-lopez

## Installation

### Requirements

Before installing the project, make sure the following dependencies are installed:

- ROS 2 Jazzy (tested on Ubuntu 24.04)
- Gazebo Harmonic
- ONNX Runtime

#### ONNX Runtime

The ONNX Runtime library is required to run inference in the `g1_locomotion` package.

You can check whether it is already installed by running:

```bash
ldconfig -p | grep onnxruntime
```

If no output appears, install ONNX Runtime with the following commands:
```bash
wget https://github.com/microsoft/onnxruntime/releases/download/v1.17.1/onnxruntime-linux-x64-1.17.1.tgz

tar -xvzf onnxruntime-linux-x64-1.17.1.tgz
sudo cp -r onnxruntime-linux-x64-1.17.1/include/* /usr/local/include/
sudo cp onnxruntime-linux-x64-1.17.1/lib/libonnxruntime.so* /usr/local/lib/
sudo ldconfig
```
After installation, run the verification command again to confirm that ONNX Runtime was installed successfully.

### Workspace Configuration

First, create a ROS 2 workspace:
```bash
mkdir -p ws/src 
cd ws/src
```

Clone this repository inside the `src` directory.

Then, go back to the workspace root and build the packages:
```bash
cd ..

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
The repository is now ready to use.

## Usage

After installing the repository and sourcing the workspace, start the simulation and the `policy_manager` with the main launcher:

```bash
ros2 launch g1_locomotion policy_manager.launch.py
```

This launcher supports switching between locomotion policies during execution. The initial policy is defined by `default_policy` in `robot.yaml`.

### Fixed-Policy Mode

To use a single policy without the policy manager, run:

```bash
ros2 launch g1_locomotion g1_locomotion.launch.py
```

It starts the locomotion stack using the policy defined by `default_policy` in `robot.yaml`. In this mode, the policy remains fixed and cannot be changed during execution.

### Running Components Separately

Start one of the following nodes, depending on whether policy switching is required.

For policy switching, start the policy manager:

```bash
ros2 run g1_locomotion policy_manager_main
```

For a fixed policy, start the inference node:

```bash
ros2 run g1_locomotion g1_locomotion_main
```

Then start the simulation:

```bash
ros2 launch g1_sim launch_g1_sim.launch.py
```

### Important: Startup Order

**Always start the policy manager or the fixed-policy inference node BEFORE launching the simulation.**

Otherwise, the controller may not send commands in time, causing the robot to fall during startup.

### Policy Selection

To switch between locomotion policies during execution manualy, open a new terminal, source the workspace, and run:

```bash
ros2 run g1_locomotion policy_selector.py
```

The policy selector provides an interactive command-line interface that displays a numbered list of the modes currently supported by the `policy_manager`.

To switch to a different mode, enter its corresponding number and press Enter. This allows switching between locomotion modes without restarting the simulation or the policy manager.