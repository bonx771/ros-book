# Chapter 1

## Equipment

---

### 1. Introduction

The experiments are conducted on a Clearpath Warthog mobile robot platform. The experimental system consists of the Warthog onboard computer, a remote-control workstation, an NVIDIA Jetson computer, and a LiDAR sensor. All devices communicate through the same Ethernet network.

This hardware architecture separates low-level robot operation from computationally intensive navigation tasks. The Warthog onboard computer provides access to the robot platform, while the Jetson computer executes the localization, navigation, and motion-control algorithms. The remote-control workstation is used by the operator to monitor and control the complete system.

---

### 2. System Components

#### 2.1 Warthog Onboard Computer

The onboard computer is installed directly on the Warthog robot and has the following IP address:

```text
192.168.166.1
```

This computer acts as the main interface to the robot hardware. It provides access to the Warthog platform and exchanges robot data and control commands with the other computers through the Ethernet network.

#### 2.2 Remote-Control Workstation

The central workstation is used for remote operation, system monitoring, visualization, and experiment supervision. It is configured with the following static IP address:

```text
192.168.166.102
```

The operator uses this computer to connect remotely to the Warthog and Jetson computers, inspect ROS topics, visualize sensor data, and supervise the experimental process.

#### 2.3 NVIDIA Jetson Computer

The NVIDIA Jetson computer is connected to the Warthog through Ethernet and is configured with the following static IP address:

```text
192.168.166.207
```

The Jetson provides the main computational resources for high-level robot functions, including:

- Localization and state estimation
- Path planning and autonomous navigation
- Motion-control algorithms
- LiDAR data processing
- Obstacle detection and avoidance

Separating these algorithms from the Warthog onboard computer reduces its computational load and makes the software architecture easier to develop and maintain.

#### 2.4 LiDAR Sensor

The LiDAR sensor is used to perceive the surrounding environment. Its IP address is:

```text
192.168.166.200
```

LiDAR measurements are transmitted over Ethernet and processed by the navigation system. These measurements can be used for mapping, localization, obstacle detection, and local path planning.

---

### 3. Network Configuration

The four devices belong to the `192.168.166.0/24` network. Their addresses and primary functions are summarized below.

| Device | IP address | Address type | Primary function |
|---|---:|---|---|
| Warthog onboard computer | `192.168.166.1` | Configured address | Robot hardware interface and data exchange |
| Remote-control workstation | `192.168.166.102` | Static | Remote control, monitoring, and visualization |
| NVIDIA Jetson computer | `192.168.166.207` | Static | Localization, navigation, and control algorithms |
| LiDAR sensor | `192.168.166.200` | Configured address | Environmental perception |

The logical network topology is shown below.

```text
                         Ethernet network
                         192.168.166.0/24
                                  |
          +-----------------------+-----------------------+
          |                       |                       |
+--------------------+   +--------------------+   +--------------------+
| Warthog computer   |   | NVIDIA Jetson      |   | LiDAR sensor       |
| 192.168.166.1      |<->| 192.168.166.207   |   | 192.168.166.200   |
+--------------------+   +--------------------+   +--------------------+
          ^
          |
+----------------------------+
| Remote-control workstation |
| 192.168.166.102             |
+----------------------------+
```

All IP addresses must be unique and configured in the same subnet. A subnet mask of `255.255.255.0` allows the devices to communicate directly without routing between different networks.

---

### 4. Communication Check

Before starting an experiment, network connectivity should be verified from the remote-control workstation:

```bash
ping 192.168.166.1
ping 192.168.166.207
ping 192.168.166.200
```

The Jetson computer should also be able to communicate with both the Warthog computer and the LiDAR sensor:

```bash
ping 192.168.166.1
ping 192.168.166.200
```

Successful responses confirm basic Ethernet connectivity. ROS nodes, sensor drivers, and navigation algorithms should only be launched after all required devices are reachable.

---

### 5. Summary

The experimental platform uses a distributed computing architecture. The Warthog onboard computer interfaces with the mobile robot, the Jetson performs high-level localization and navigation processing, the LiDAR provides environmental measurements, and the remote-control workstation enables the operator to supervise the complete system.
