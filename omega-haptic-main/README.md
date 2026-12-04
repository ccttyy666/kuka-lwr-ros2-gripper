# omega-haptic
This repository contains the package to interface the Force Dimension Omega haptic device with ROS

## Hardware Dependencies

**OS**: Ubuntu 22.04
**ROS**: Humble

## Overview

These package is made to enable the communication between the Omega haptic device and ROS-based systems. It enables to read position, and velocities from the Omega and allows to command a wrench which can be felt as haptic feedback by the operator.
This repository has the following branches (be sure to select the correct one based on your ROS distro before beginning installation).

* noetic
* humble 

## Build Instructions

It is assumed that [ROS 2 Humble has been installed](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) on the system in question.

#### Set up Workspace

The following instructions assume that a [workspace] (https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) has been created at `$HOME/ros2_ws` and that the *source space* is at `$HOME/ros2_ws/src`. Update paths appropriately if they are different on the build machine.

The following instructions should setup a ROS 2 workspace where you will clone the current repository.

```bash

mkdir -p ~/ros2_ws/src

```

#### Install Force Dimension SDK 

It enables users to easily add haptic capability to their application by hiding all the complexity of haptic device programming. This software is composed of two parts, namely the **Haptic SDK** and **Robotic SDK**.

First, **download the drivers** present at the [Force Dimension SDK](https://www.forcedimension.com/software/sdk) page. Be careful to select
the ones for a Linux installation on your machine. This will download a file named sdk-Y.Y.Y-linux-x86_64-gcc.tar.gz where Y.Y.Y is the current version of the SDK. 

Second, go to the directory where these files have been downloaded. Open a terminal and run:

```bash

tar -xvzf sdk-Y.Y.Y-linux-x86_64-gcc.tar.gz

```
Remember to substitute *Y.Y.Y* with your installed version of the SDK.

At this point a folder named *sdk-Y.Y.Y* is created inside the current directory.
The next step is to build the drivers so that your PC can recognize the Novint Falcon.

```bash

cd sdk-Y.Y.Y
gedit Makefile

```

This will open the Makefile inside a text editor. Copy and paste the following lines inside the Makefile (Make sure to 
change Y.Y.Y with your installed version of the SDK).

```bash

install:
    cp include/* /usr/local/include
    cp lib/release/*/* /usr/local/lib
    chmod 755 /usr/local/lib/libdhd.so.Y.Y.Y
    chmod 755 /usr/local/lib/libdrd.so.Y.Y.Y
    chmod 755 /usr/local/lib/libdhd.a
    chmod 755 /usr/local/lib/libdrd.a
    ln -s /usr/local/lib/libdhd.Y.Y.Y.so /usr/local/lib/libdhd.so
    ln -s /usr/local/lib/libdrd.Y.Y.Y.so /usr/local/lib/libdrd.so

uninstall:
    rm /usr/local/include/dhdc.h
    rm /usr/local/include/drdc.h
    rm /usr/local/lib/libdhd.a
    rm /usr/local/lib/libdhd.so.Y.Y.Y
    rm /usr/local/lib/libdhd.so
    rm /usr/local/lib/libdrd.a
    rm /usr/local/lib/libdrd.so.Y.Y.Y
    rm /usr/local/lib/libdrd.so
```

Save and close the Makefile. In the same terminal run:

```bash
sudo make install

```

This will correctly build and install the SDK on your machine.

#### Clone the repo and set permissions

Last step is to clone the repository and set permissions for the haptic device to be recognized.
To do so simply open a terminal and run the following commands:

```bash

cd ros2_ws/src
git clone https://github.com/AleBarte/omega-haptic.git
sudo cp omega-haptic/udev_rules/42-omega-udev.rules /etc/udev/rules.d/

# You might need to reboot your PC after this command. To do so run:
sudo reboot

# Build 
cd ..
colcon build --symlink-install

```

## Test the Omega

```bash

cd ros2_ws
source install/setup.bash
ros2 run omega master

```

This should connect the Omega with your PC.
Automatic calibration should start.

Now open another terminal and run the following command:

```bash

ros2 topic pub /omega/force_feedback geometry_msgs/WrenchStamped "header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: ''
wrench:
  force:
    x: 0.0
    y: 0.0
    z: 3.0
  torque:
    x: 0.0
    y: 0.0
    z: 0.0"

```

Now try to move the device up and down without keeping the forceps closed.
Try doing the same while keeping the forceps pressed. You should feel resistance while moving the device downwards


### Contacts <a name="contact"></a>
Alessandro Bartesaghi (alessandro.bartesaghi@polimi.it)



