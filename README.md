# LLM-Driven ROS 2 Multi-Robot Warehouse Automation

A ROS 2 and Gazebo warehouse-navigation project featuring two namespace-isolated mobile robots, natural-language destination commands, Nav2 navigation, moving obstacles, and tools for measuring navigation and multi-robot coordination.

The accompanying research paper is:

**“Semantic Action Filtering for Redundant Command Suppression in LLM-Driven ROS 2 Multi-Robot Warehouse Automation.”**

## Project overview

The simulated warehouse contains four colour-coded storage lots—**Red, Green, Blue, and Yellow**—and an origin location. The project is organized around two robots running in separate ROS 2 namespaces:

- `/bot1`
- `/bot3`

Each robot has its own navigation topics and Nav2 configuration. Natural-language commands are interpreted by an input node and published as destination requests. A navigation node converts the selected destination into a Nav2 goal.

The warehouse world also includes moving obstacles. A ROS 2 node commands these obstacles to patrol through the environment so that the robots must navigate in a changing scene.

## Main features

- **Multi-robot simulation:** two robots are spawned in the same Gazebo warehouse world.
- **ROS 2 namespace separation:** robot-specific topics and navigation configuration are grouped under `/bot1` and `/bot3`.
- **Natural-language commands:** the input nodes support destination phrases, colour abbreviations and common spelling variations.
- **Destination memory and follow-up commands:** the input-node implementation maintains conversational history and supports commands such as returning to a previous destination.
- **Nav2 navigation:** AMCL, NavFn, DWB and the Nav2 Behaviour Tree navigation stack are configured for navigation.
- **Dynamic obstacles:** three moving warehouse obstacles are driven by a dedicated ROS 2 node.
- **Semantic action filtering:** the research work studies filtering redundant destination legs and suppressing repeated single-target requests based on robot state.
- **Evaluation utilities:** scripts are included for API-latency benchmarking, navigation event logging, obstacle-avoidance measurements and multi-robot coordination metrics.

## System architecture

```text
Operator command
      |
      v
Natural-language input node
      |
      v
Destination parsing / command filtering
      |
      v
/<robot_namespace>/target_lot
      |
      v
Lot navigation node
      |
      v
Nav2 goal execution
      |
      v
AMCL + NavFn + DWB + Behaviour Tree
      |
      v
Robot navigation in Gazebo
      |
      +---- /<robot_namespace>/lot_status
      |
      v
Metrics and evaluation scripts
```

The two robots use separate namespaces and robot-specific Nav2 parameter files. They share the simulated warehouse environment.

## Repository structure

```text
llm-ros2-multi-robot-warehouse-navigation/
├── README.md
├── .gitignore
├── docs/
│   └── SAF_IEEE_6pages.pdf
└── ros2_ws/
    └── src/
        └── warehouse_bot/
            ├── config/
            ├── launch/
            ├── maps/
            ├── resource/
            ├── test/
            ├── urdf/
            ├── warehouse_bot/
            ├── worlds/
            ├── package.xml
            ├── setup.cfg
            └── setup.py
```

Generated ROS 2 directories such as `build/`, `install/`, and `log/` should not be committed.

## Technology stack

- ROS 2 Jazzy
- Gazebo Harmonic / `ros_gz`
- Nav2
- AMCL
- NavFn global planner
- DWB local controller
- Python
- Groq and OpenRouter API benchmarking
- Gazebo SDF and robot URDF

> The package metadata identifies ROS 2 Jazzy and Gazebo Harmonic as the target environment. The exact dependency versions used for the original experiments were not pinned in the project archive.

## Platform note

This repository contains a ROS 2 Jazzy and Gazebo Harmonic simulation. The launch and build commands below are written for an Ubuntu environment with ROS 2 Jazzy installed. If you are managing the Git repository from Windows, that is fine; run the ROS 2 simulation from a compatible Ubuntu/Linux ROS 2 environment rather than assuming these Linux commands run directly in Windows PowerShell.

## Setup

### 1. Install the required environment

Install ROS 2 Jazzy and the Gazebo/ROS integration packages for your Ubuntu installation. Install the Nav2 packages and development tools required by the workspace.

In this repository, the ROS 2 workspace directory is named `ros2_ws`. The workspace uses packages including:

- `rclpy`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `std_msgs`
- `robot_state_publisher`
- `ros_gz_sim`
- `ros_gz_bridge`
- `nav2_bringup` and the Nav2 server packages
- `nav2_simple_commander`

### 2. Clone the repository

```bash
git clone https://github.com/<YOUR_USERNAME>/llm-ros2-multi-robot-warehouse.git
cd llm-ros2-multi-robot-warehouse
```

Replace `<YOUR_USERNAME>` with your GitHub username.

### 3. Build the ROS 2 workspace

```bash
source /opt/ros/jazzy/setup.bash

cd ros2_ws

rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install

source install/setup.bash
```

If you open a new terminal, source both the ROS 2 installation and the workspace overlay again:

```bash
source /opt/ros/jazzy/setup.bash
source ~/path/to/llm-ros2-multi-robot-warehouse/ros2_ws/install/setup.bash
```

## Running the simulation

Run each command in a separate terminal. Source the ROS 2 installation and workspace overlay in every terminal.

### Terminal 1 — Start Gazebo and spawn both robots

```bash
ros2 launch warehouse_bot spawn_multi_launch.py
```

### Terminal 2 — Start the Nav2 stacks

```bash
ros2 launch warehouse_bot bringup_multi_launch.py
```

### Terminal 3 — Start the navigation node for Bot 1

```bash
ros2 run warehouse_bot lot_navigator --ros-args -r __ns:=/bot1
```

### Terminal 4 — Start the navigation node for Bot 3

```bash
ros2 run warehouse_bot lot_navigator --ros-args -r __ns:=/bot3
```

### Terminal 5 — Start Bot 1's command input

```bash
ros2 run warehouse_bot lot_input_bot1
```

### Terminal 6 — Start Bot 3's command input

```bash
ros2 run warehouse_bot lot_input_bot3
```

Wait for Gazebo, Nav2 and the navigation nodes to become ready before entering commands. Launch names and runtime behaviour may need adjustment for a different ROS 2 or Gazebo installation.

## Example commands

The command input nodes are designed to interpret natural-language requests for the available destinations. Examples include:

```text
go to red
take me to green
grn
go to blue then yellow
go home
go back
stop
```

The available destinations in the navigation node are:

| Destination | Description |
|---|---|
| `red` | Red storage lot |
| `green` | Green storage lot |
| `blue` | Blue storage lot |
| `yellow` | Yellow storage lot |
| `origin` | Starting location |

## Evaluation and logging tools

The package includes scripts for collecting and analysing different aspects of the system:

| Script | Purpose |
|---|---|
| `latency_benchmark.py` | Compares chat-completion API response latency for configured providers |
| `metrics_logger.py` | Records navigation status events and completion metrics |
| `obstacle_avoidance_logger.py` | Records obstacle-avoidance trial outcomes, replans and duration |
| `coordination_metrics_logger.py` | Records waiting time and coordination events across robots |
| `dynamic_obstacles_mover.py` | Moves the dynamic obstacles in the Gazebo world |

CSV files included in the source package are experiment outputs from the archived project snapshot. They should be interpreted with the corresponding experiment configuration and methodology.

## Research paper

The `docs/` directory contains the accompanying six-page paper:

**Semantic Action Filtering for Redundant Command Suppression in LLM-Driven ROS 2 Multi-Robot Warehouse Automation**

The paper describes Semantic Action Filtering (SAF), a state-aware layer intended to remove consecutive duplicate destination legs and suppress a repeated single-target request when the robot is already heading to that destination. It also discusses Groq/OpenRouter comparison, dynamic-obstacle navigation and multi-robot coordination.

The paper reports a controlled seven-command demonstration in which redundant Nav2 goal-leg dispatches were reduced from 7 to 5 (29%). It also reports API latency measurements of 229 ms mean for Groq and 1.079 s mean for OpenRouter. The paper explicitly notes that several larger-scale SAF and overhead measurements were still pending and that the navigation and multi-robot datasets were limited and asymmetric. These results should therefore be read with the stated experimental limitations, not as broad performance guarantees.

## Important repository and security notes

**Do not publish API credentials.** The uploaded source archive contains API keys embedded directly in Python files. Revoke or rotate those keys with their providers before making the repository public. Remove the hardcoded credentials from the source and load replacement keys from environment variables or a local, untracked `.env` file. Never commit `.env` files or real API keys.

Before publishing, also verify that the committed code matches the paper's provider descriptions and experimental configuration. In the supplied archive, both `lot_input_bot1.py` and `lot_input_bot3.py` currently contain Groq endpoint configuration, while `latency_benchmark.py` contains a separate Groq/OpenRouter comparison. Update the implementation or document this difference accurately before claiming that the two live robot nodes use different providers.

The project archive also contains generated build/install/log outputs and Python cache files. Keep those out of version control.

## Current scope and limitations

- The environment is a Gazebo simulation; the archive does not establish physical-robot deployment.
- The warehouse configuration contains two robot namespaces (`bot1` and `bot3`).
- The paper identifies limited and asymmetric navigation trials.
- Large-scale SAF precision/recall and false-suppression evaluation, detailed overhead profiling and broader scalability testing are identified as future work in the paper.
- Results depend on the archived software, simulation world, configuration and test procedure.

## Citation

If you use this project or build on the research, please cite the accompanying paper:

> Vidhessh J, R. K. Rahul, Amesh Sourov SR, and Seenu Nagarajan, “Semantic Action Filtering for Redundant Command Suppression in LLM-Driven ROS 2 Multi-Robot Warehouse Automation.”

## Contributors

- Vidhessh J
- R. K. Rahul
- Amesh Sourov SR
- Seenu Nagarajan

Department of Mechanical Engineering, Amrita School of Engineering, Amrita Vishwa Vidyapeetham, Chennai, India.

---

**Note:** This repository documents the supplied project snapshot. Review the source, credentials, dependencies and launch sequence on your machine before treating the instructions as a verified clean installation.
