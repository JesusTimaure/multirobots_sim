FROM osrf/ros:humble-desktop-jammy

RUN echo 'Acquire::ForceIPv4 "true";' > /etc/apt/apt.conf.d/99force-ipv4

EXPOSE 50002
ARG DEBIAN_FRONTEND=noninteractive
ARG USERNAME=multirobots
ARG USER_UID=1000
ARG USER_GID=$USER_UID

# Workaround for the expired GPG key (not needed anymore, but I let it there just in case)
#RUN rm /etc/apt/sources.list.d/ros2-latest.list \
#  && rm /usr/share/keyrings/ros2-latest-archive-keyring.gpg

#RUN apt-get update \
#  && apt-get install -y ca-certificates curl

#RUN export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F \" '{print $4}') ;\
#    curl -L -s -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb" \
 #   && apt-get update \
 #   && apt-get install /tmp/ros2-apt-source.deb \
 #   && rm -f /tmp/ros2-apt-source.deb

# Install tools
RUN apt-get update && apt-get install -y --fix-missing \
    git wget curl python3-pip nano net-tools terminator

# Install required packages
RUN apt-get update && apt-get install -y \
    liblapack-dev \
    libblas-dev \
    libatlas-base-dev \
    libopencv-dev \
    libgeographic-dev \
    geographiclib-tools \
    ros-humble-tf2-eigen \
    ros-humble-tf2-ros \
    ros-humble-nav-msgs \
    ros-humble-sensor-msgs \
    ros-humble-visualization-msgs \
    ros-humble-geographic-msgs \
    x11-apps \
    rviz \
    ros-humble-xacro \
    libeigen3-dev \
    libboost-all-dev \
    libceres-dev \
    libgoogle-glog-dev \
    libgflags-dev \
    libsuitesparse-dev \
    libyaml-cpp-dev \
    ros-humble-cv-bridge \
    ros-humble-image-transport \
    ros-humble-image-transport-plugins \
    ros-humble-rosbag2 \
    ros-humble-rosbag2-storage-mcap \
    ros-humble-octomap \
    ros-humble-octomap-ros \
    ros-humble-octomap-server \
    ros-humble-octomap-msgs \
    ros-humble-octomap-rviz-plugins \
    htop \
    nvtop \
    libfcl-dev \
    libgtk2.0-dev \
    pkg-config \
    libavcodec-dev \
    libavformat-dev \
    libswscale-dev \
    && rm -rf /var/lib/apt/lists/*

# --- ADDED: Permanent Python Dependencies ---
# These are required for the PX4 Kconfig system used during colcon build

RUN python3 -m pip install --no-cache-dir --upgrade pip setuptools wheel

RUN python3 -m pip install --no-cache-dir \
    kconfiglib \
    jsonschema \
    pyros-genmsg \
    pyoctomap \
    ompl==2.0.0 \
    python-fcl \
    ruckig

# Install GeographicLib geoid datasets
RUN mkdir -p /usr/share/GeographicLib/geoids && geographiclib-get-geoids egm96-5

# Create the non-root user
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME \
    && apt-get update \
    && apt-get install -y sudo \
    && echo $USERNAME ALL=\(root\) NOPASSWD:ALL > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME
    
# Modification of /etc/passwd to use /bin/bash as the default shell and get back auto-completion in terminator
RUN sed -i 's:/bin/sh:/bin/bash:' /etc/passwd 
 
WORKDIR /home/$USERNAME/multirobots_ws/src
RUN git clone https://github.com/Adrien420/Micro-XRCE-DDS-Agent.git /tmp/Micro-XRCE-DDS-Agent && \
    cd /tmp/Micro-XRCE-DDS-Agent && \
    git checkout 390f2c7b2cef2a30a85c1394c0d0cc8fac1345ae && \
    mkdir -p build && \
    cd build && \
    cmake .. && \
    make -j$(nproc) && \
    make install && \
    ldconfig && \
    rm -rf /tmp/Micro-XRCE-DDS-Agent
    
# WORKDIR // cd
WORKDIR /home/$USERNAME
# PX4 dependencies
RUN apt-get update && \
    git clone --recursive https://github.com/Adrien420/PX4-Autopilot.git && \
    cd PX4-Autopilot && \
    bash Tools/setup/ubuntu.sh && \
    cd .. && rm -rf PX4-Autopilot

# ros_gz_sim & gz_ros2_contol dependencies

# We copy the packages ros_gz_sim & gz_ros2_contol (which will be erased by host's packages during the docker run), so that we can install their dependencies
COPY multirobots_ws/src/gz_ros2_control /home/$USERNAME/multirobots_ws/src/gz_ros2_control
COPY multirobots_ws/src/ros_gz/ros_gz_sim /home/$USERNAME/multirobots_ws/src/ros_gz/ros_gz_sim
WORKDIR /home/$USERNAME/multirobots_ws
ENV GZ_VERSION=harmonic
RUN rosdep update && \
    (rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y || \
    rosdep install -r --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y)
	
# Change the owner of the home repository (recursively) : root -> multirobots
RUN chown -R $USERNAME:$USERNAME /home/$USERNAME
# Set the default user
USER $USERNAME
WORKDIR /home/$USERNAME

# This prevents the "dubious ownership" error across all submodules and mounted volumes
RUN git config --global --add safe.directory '*'

# Source ROS setup files
RUN echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && \
    echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> ~/.bashrc && \
    echo "if [ -f ~/multirobots_ws/install/setup.bash ]; then source ~/multirobots_ws/install/setup.bash; fi" >> ~/.bashrc && \
    echo "export PX4_DIR=~/multirobots_ws/src/PX4-Autopilot" >> ~/.bashrc && \
    echo "export BUILD_DIR=\$PX4_DIR/build/px4_sitl_default" >> ~/.bashrc