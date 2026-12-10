# Multirobots Sim

This project provides a simulator running on Ubuntu 22.04 with ROS Humble, within a virtualized environment thanks to Docker. The 3D simulation software used for this is Gazebo Harmonic, alongside Rviz2 for the visualization of sensors' data, the visual-SLAM estimations and the obstacle-free paths. The original simulation platform features a heterogeneous fleet of robots, including Robotnik Summit XL ground robots and drones using the PX4 software. These robots operate within a non-structured virtual environment, modeled as a forest. However, the additions of the modules for visual-SLAM, path planning and trajectory generation are only applied on a singular drone context. The simulation pipeline also presents the novelty of a CBF-QP based safety filter on the commanded velocity of the quadrotor such that it never exceeds a safe threshold.

The primary purpose of this simulation is to provide a reliable tool for developing, testing and saving data relating to autonomy algorithms, particularly in the areas of exploration, navigation and perception. More specifically, it aims to provide an environment suitable for algorithms designed to enable mobile ground and air robots to collaborate in an unstructured environment (in this case, a non-urban setting).

![Screenshot of a simulation in Gazebo & Rviz of 1 drone and one Summit XL](/Images/screenshot_simu.png)

## Table of Contents

[Packages Overview](#packages-overview)

[Installation](#installation)

[Usage](#usage)

[Troubleshooting](#troubleshooting)

## Packages Overview

- **gazebo_sim &nbsp;:**

Contains the launch files and nodes used to run the simulation & control the robots simulated, making use of the other packages integrated in this project. Includes as well the sdf file and models defining the environment of the simulation (the forest).

- **PX4-Autopilot &nbsp;:**

Contains, among other things, the drone's description files (in sdf format), located in the `Tools/simulation/gz` folder. It also contains the source code for the PX4 firmware, which is the software that enables the drone to operate. Furthermore, communication between the drone's topics  and those of ROS2 is provided by the μXRCE-DDS communication middleware. The PX4 firmware, which manages the drone as a whole, directly contains the client part of that middleware. PX4-Autopilot also containts the modified Position Controller with the added CBF-QP safety filters on the commanded velocity.

- **Micro-XRCE-DDS-Agent &nbsp;:**

Contains the agent part of the μXRCE-DDS communication middleware.

- **px4_msgs &nbsp;:**

Enables the creation of ROS2 messages with the same definition as those used by the μXRCE-DDS client with PX4 firmware.

- **QGroundControl &nbsp;:**

Open-source software that acts as a ground control station. Without communication with this software, the drone cannot exit safety mode and therefore cannot be controlled.

- **summit_xl_description &nbsp;:**

Contains the Summit XL's description files, as well as the configuration file for the controllers.

- **robotnik_sensors &nbsp;:**

Contains the description files of a variety of sensors for the Summit XL.

- **ugv_gazebo_sim &nbsp;:**

Contains the files needed for the simulation of some Agilex's mobile robots. However the ranger mini is the only one to be implemented in this project, and some issues are still remaining. Especially, the controllers fail to load properly quite frequently, making them kind of unsuable for now.

- **gz_ros2_control &nbsp;:**

Provides the plugin libgazebo_ros2_control.so (used in `summit_xl_description/urdf/bases/summit_xl_base.gazebo.xacro` for instance). This plugin enables the use of controllers in the simulation.

- **ros_gz &nbsp;:**

Contains several other packages needed for this project.

-> ros_gz_sim : Includes the node create, which is used to spawn the Summit XL in the simulation thanks to the urdf files, via the robot_description topic.

-> ros_gz_bridge : Enables the creation of communication bridges between the topics of ROS & Gazebo, thanks to the parameter_bridge node.

- **sdformat_urdf &nbsp;:**

Provides a plugin that automatically converts sdf files published via robot_state_publisher.

- **VINS-Fusion-ROS2-humble &nbsp;:**

Fork of [JanekDev/VINS-Fusion-ROS2-humble-arm](https://github.com/JanekDev/VINS-Fusion-ROS2-humble-arm), itself a ROS2 Humble port of [HKUST-Aerial-Robotics/VINS-Fusion](https://github.com/HKUST-Aerial-Robotics/VINS-Fusion). Provides the `vins` and `global_fusion` nodes used for the stereo visual-inertial odometry (VIO) pipeline, which estimates the drone's pose from its onboard stereo camera and IMU.

- **vins_px4 &nbsp;:**

Contains the nodes and launch files bridging the VINS-Fusion VIO pipeline with PX4. Includes `bridge_node` (forwards VIO odometry to PX4 as external vision data over μXRCE-DDS), `gps_noise_node` (simulates noisy GPS for fusion with GPS), `path_planner_node` and the Octomap integration (3D obstacle mapping from a pre-generated `.bt` file for path planning), `traj_gen_offboard_node` (to set the quadrotor in Offboard mode and forwarding the trajectory setpoint to the PX4 controller) and `cbfqp_timer_node` (publishes solve/run time metrics for the CBF-QP safety filter).

- **px4_planner_interface &nbsp;:**

Defines the ROS2 action interface used by `path_planner_node` and `traj_gen_offboard_node` in `vins_px4` to request and track drone path-planning goals.

## Installation
	
### -&nbsp; Install & setup docker (based on this [tutorial](https://faun.pub/ros2-humble-gui-docker-container-a-step-by-step-guide-c541b73fe141)) &nbsp;:

- **Install docker and its dependencies &nbsp;:**

```
sudo apt update

sudo apt install -y apt-transport-https ca-certificates curl software-properties-common

curl -fsSL https://download.docker.com/linux/ubuntu/gpg | sudo gpg --dearmor -o /usr/share/keyrings/docker-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/docker-archive-keyring.gpg] https://download.docker.com/linux/ubuntu $(lsb_release -cs) stable" | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null

sudo apt update

sudo apt install -y docker-ce
```
- **(Optional) Use Docker without needing sudo privileges &nbsp;:**

```
sudo groupadd docker
sudo usermod -aG docker $(whoami)
```

Then restart the system to apply the group changes.

### -&nbsp; Clone the project &nbsp;:

- **Clone the main repository &nbsp;:**
```
git clone --recursive https://github.com/JesusTimaure/multirobots_sim.git

# Install Git LFS to pull large files
cd multirobots_sim/
sudo apt-get install git-lfs
git lfs pull
```
- **Setup the repository &nbsp;:**

```
# switch on branches defined by .gitmodules
git submodule foreach -q --recursive 'git switch $(git config -f $toplevel/.gitmodules submodule.$name.branch || echo master)' 

# Init PX4-Autopilot package's submodules
cd multirobots_ws/src/PX4-Autopilot
git submodule update --init --recursive 
```

### -&nbsp; Build the docker image &nbsp;:
	
```	
docker build --network=host --build-arg USER_UID=$(id -u) -t cristal-container -f Docker/Dockerfile .
```

### -&nbsp; (Optional) Configuration to use GPU acceleration in Docker with NVIDIA GPUs (cf [nvidia_doc](https://docs.nvidia.com/ai-enterprise/deployment/vmware/latest/docker.html)) &nbsp;:

- **Installation &nbsp;:**

```
# Configure the production repository
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
  && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list

# Update the packages list from the repository
sudo apt-get update

# Install the NVIDIA Container Toolkit packages
export NVIDIA_CONTAINER_TOOLKIT_VERSION=1.17.8-1
sudo apt-get install -y \
    nvidia-container-toolkit=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    nvidia-container-toolkit-base=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    libnvidia-container-tools=${NVIDIA_CONTAINER_TOOLKIT_VERSION} \
    libnvidia-container1=${NVIDIA_CONTAINER_TOOLKIT_VERSION}
```

- **Configuration &nbsp;:**

```
# Configure the container runtime by using the nvidia-ctk command
sudo nvidia-ctk runtime configure --runtime=docker

# Restart the Docker daemon
sudo systemctl restart docker
```

## Usage

### -&nbsp; Run the container &nbsp;:

```
./Docker/docker_run_intel.sh
```

If you are using NVIDIA GPU acceleration, it is recommended to run this script instead:

```
./Docker/docker_run_nvidia.sh
```

Then, export these environment variables :

```
export __NV_PRIME_RENDER_OFFLOAD=1
export __GLX_VENDOR_LIBRARY_NAME=nvidia
```

If you want to open multiple terminal windows going to the same Docker container, run:
```
docker exec -it multirobots_sim bash
```

### -&nbsp; Compile the first time (or after rebuilding the docker image) &nbsp;:

- **Compile the PX4-Autopilot package &nbsp;:**

```
cd ~/multirobots_ws/src/PX4-Autopilot
make clean
make distclean
make px4_sitl 
```

- **Compile the packages &nbsp;:**

The ros_gz_bridge package needs about **8G of RAM** to compile without problems.  
You can check if you have enough with the following command line :

```
free -h
```

If you don't, you can either create a temporary swap file (you can replace the 4G with what is needed for you) 
```
sudo fallocate -l 4G /swapfile
sudo chmod 600 /swapfile
sudo mkswap /swapfile
sudo swapon /swapfile
```
Or instead follow the steps in the next instruction:
I would recommend limiting the amount of cores involved in the computation. Currently the instruction suggests 6 cores
to compile only the ros_gz_bridge package first :

```
cd ~/multirobots_ws
export MAKEFLAGS=”-j6”
colcon build --packages-select ros_gz_bridge
```

Aftewards, compile the other packages while specifying the amount of cores and also how many packages to compile at the same time, in the example I am limiting it to 3 packages for safety. This generates a slow but safe compilation:

```
export MAKEFLAGS=”-j6”
colcon build --parallel-workers 3
source install/setup.bash
```

### -&nbsp; Run launch files & nodes &nbsp;:

- **Launch the simulation &nbsp;:**

Launch arguments &nbsp;:

| Argument | Type | Default Value | Usage |
| :---: | :---: | :---: | :---: |
| `headless` | bool | True | Choose whether you launch Gazebo in headless mode 
| `rviz` | bool | True | Choose whether you launch Rviz or not |
| `rosbag` | bool | False | Choose whether you register data with rosbag or not |
| `vins_fusion` | bool | True | Choose whether to enable the VINS-Fusion pipeline |
| `octomap` | bool | True | Enable Octomap 3D mapping |
| `nb_summits` | int | 0 | Choose the number of Summit XL to spawn |
| `nb_drones` | int | 1 | Choose the number of drones to spawn |
| `nb_rangers` | int | 0 | Choose the number of ranger_mini to spawn |

Command for launching the simulation with visual-SLAM and path planning &nbsp;:

```
ros2 launch vins_px4 multirobots_vins.launch.py
```

- **Parameters to modify in QGroundControl &nbsp;:**
To properly forward visual-SLAM odometry estimations to the PX4 certain parameters must be set in QGroundControl
In QGroundControl go to the top left icon -> Vehicle Configuration -> Parameters (in the bar on the left) -> Now set the following parameters
| Parameter | Value | Meaning |
| :---: | :---: | :---: |
| EKF2_EV_CTRL | 11 | To receive horizontal position, vertical position and yaw from visual-SLAM|
| EKF2_HGT_REF | 1 | To select GPS as the reference sensor for altitude estimation |
| EKF2_EV_DELAY | 10 | Difference between timestamp between visual-SLAM estimations and IMU measurements in the drone's navigation filter |
| EKF2_DELAY_MAX | 500 | Maximum delay of all aiding sensors |
| EKF2_EV_POS_X | 0 | 0 offset between visual-SLAM estimation and vehicle's body frame |
| EKF2_EV_POS_Y | 0 | 0 offset between visual-SLAM estimation and vehicle's body frame |
| EKF2_EV_POS_Z | 0 | 0 offset between visual-SLAM estimation and vehicle's body frame |

- **Commanding the drone &nbsp;:**
To properly use the drone and direct its movement, 3 terminal are windows, one for the user to run
```
ros2 launch vins_px4 multirobots_vins.launch.py
```
The second one to run the trajectory generator which will make the drone take off and increase its altitude by 3 m
```
ros2 run vins_px4 traj_gen_offboard_node --ros-args -p use_sim_time:=true
```
The third one the user publishes the goal coordinates to the ROS 2 structure. Here in the command there is the example of the goal coordinates of {x: 23.0, y: -15.0, z: 6.0}. These could be swapped with other valid coordinates
```
ros2 topic pub /drone_1/new_goal geometry_msgs/msg/Point "{x: 23.0, y: -15.0, z: 6.0}" -1
```

- **Play a rosbag &nbsp;:**

Launch arguments &nbsp;:

| Argument | Type | Default Value | Usage |
| :---: | :---: | :---: | :---: |
| `name` | str | '' | Name of the rosbag to play |

Command (example) &nbsp;:

```
ros2 launch gazebo_sim play_rosbag.launch.py name:=some_rosbag_name
```

- **Run teleop nodes &nbsp;:**

Node arguments &nbsp;:

| Node | Argument | Type | Default Value | Usage |
| :---: | :---: | :---: | :---: | :---: |
| px4_teleop.py | `drone_id` | int | 1 | ID of the drone you want to control |
| summit_teleop.py | `summit_id` | int | 1 | ID of the Summit XL you want to control |
| ranger_mini_teleop.py | `ranger_id` | int | 1 | ID of the Ranfer Mini you want to control |

Command (example) &nbsp;:

```
ros2 run gazebo_sim px4_teleop --ros-args -p drone_id:=1
```

- **Run follow path nodes &nbsp;:**

Node arguments &nbsp;:

| Node | Argument | Type | Default Value | Usage |
| :---: | :---: | :---: | :---: | :---: |
| px4_follow_path.py | `drone_id` | int | 1 | ID of the drone you want to control |
| summit_follow_path.py | `summit_id` | int | 1 | ID of the Summit XL you want to control |
| ranger_mini_follow_path.py | `ranger_id` | int | 1 | ID of the Ranfer Mini you want to control |
| x (any) | `path_name` | str | path1 (or square for the ranger) | Name of the path to follow (defined in the `config/robot_name_path.yaml` config file) |

Command (example) &nbsp;:

```
ros2 run gazebo_sim summit_follow_path --ros-args -p summit_id:=2 -p path_name:=square
```

## Troubleshooting

### -&nbsp; Launch file not working after running a new instance of a Docker container &nbsp;:

Normally, once everything has been compiled the first time, everything should work out of the box each time.
However, in a recent installation, I found it wouldn't work when running a new container, without compiling the Micro-XRCE-DDS-Agent package again.

In that case, the easiest fix for now is just to recompile it each time, with :

```
cd ~/multirobots_ws/src/Micro-XRCE-DDS-Agent/
mkdir -p build
cd build
cmake ..
make
sudo make install
sudo ldconfig

cd ~/multirobots_ws
colcon build
```

### -&nbsp; Launch file not working all of a sudden in the same Docker container &nbsp;:

If nothing has been changed in the project, it is usually caused by a gz instance still running.

To check that, use :

```
ps aux | grep gz
```

And kill any instance remaining with :

```
kill -9 <instance_id>
```

### -&nbsp; Drone not taking off despite rotors spinning &nbsp;:

If you changed something in the models or in the drone's spawn position, there is a chance its legs are inside the terrain collider.
In this case, either the drone is spawned too low, or the max_step_size (defined in `gazebo_sim/worlds/forest.sdf`) is too high and the collision isn't detected soon enough. Of course, don't lower the max_step_size too much, since it will make the simulation much slower.
