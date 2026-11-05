# Real Robot Experiments

This folder contains the code for the TurtleBot experiments presented in **"Collective Decision-Making with a Few Robots"**. Robot behavior runs locally through ROS 2 nodes, while a central computer manages the fleet, relays messages based on Vicon positions, and records experiment data.

## Folder Structure

| File or directory | Purpose |
| --- | --- |
| `central_hub.py` | Relays robot messages, checks arena boundaries, and saves experiment logs. |
| `UI_control.py` | Graphical interface for deploying code, starting and stopping nodes, and monitoring robots. |
| `cdm_ws/` | ROS 2 workspace deployed to each robot as `~/cdm_ws`. |

## Prerequisites

**Central computer:**
- Python 3.10 or later, Tkinter, and AsyncSSH.
- SSH access to each robot using keys or an SSH agent.
- Access to a Vicon position streamer providing newline-delimited JSON over TCP.

Install AsyncSSH:

```sh
python3 -m pip install asyncssh
```

**Each robot:**
- ROS 2, the TurtleBot3 packages, `colcon`, and `tmux`.
- Dependencies required by the packages in `cdm_ws/`.
- The ROS 2 environment sourced in the shell used to launch nodes.

The supplied interface uses the TurtleBot3 **Burger** model.

## Configuration

Update the following settings before running an experiment:

| File | Setting | Purpose |
| --- | --- | --- |
| `central_hub.py` | `VICON_HOST`, `VICON_PORT` | Vicon streamer's address and port; default port: `5555`. |
| `central_hub.py` | `HUB_HOST`, `HUB_PORT` | Hub listening address and port; defaults: `0.0.0.0:6000`. |
| `central_hub.py` | `ROBOT_TO_VICON` | Maps robot IDs to Vicon subject names, initially `TB1`–`TB12`. |
| `central_hub.py` | `DIST_THRESHOLD_MM` | Communication range; default: `500` mm. |
| `central_hub.py` | `ROBOT_BLOCKING_RADIUS_MM` | Radius used to model communication blocking; default: `90` mm. |
| `central_hub.py` | `X_MIN`, `X_MAX`, `Y_MIN`, `Y_MAX` | Arena boundaries in millimetres. |
| `UI_control.py` | `BASE_NET`, `ROBOT_IDS` | Robot IP prefix and IDs; initially IDs `1`–`12`. |
| `UI_control.py` | `username_for_host()` | SSH username mapping; initially `tb<ID>`. |

The interface derives each robot's ID from the last octet of its IP address. Keep these IDs consistent with the robot nodes and Vicon mapping. Configure the robot communication node to connect to the central computer's reachable IP address and hub port.

## Running an Experiment

1. Start the Vicon streamer, then launch the hub:

   ```sh
   python3 central_hub.py
   ```

2. In another terminal, launch the interface:

   ```sh
   python3 UI_control.py
   ```

3. Select the robots and click **Connect** to create their remote `tmux` sessions.

4. Click **Copy Code**, then **Build Code**. Wait for each operation to finish before continuing. These steps can be skipped if the current workspace is already installed and built.

5. Select and start the required nodes using **Start Commands**. Start **Bringup**, **Safety**, and **E-STOP** first, then the required sensor, display, communication, and controller nodes. Enable **Random Walk** when ready for autonomous motion.

6. Set **vID** before starting **CDM** to choose the number of internal voters per robot. This value is passed to the controller.

Use **Stop Commands** to interrupt selected nodes. The **E-STOP** controls require the E-STOP node to be running.


## Communication Model

The hub uses Vicon positions to determine whether messages can reach other robots. Messages are subject to:

- A communication range of `500` mm, evaluated with Gaussian distance noise whose standard deviation is 5% of the true distance.
- Blocking by another robot between sender and receiver.
- A 10% packet-drop probability for otherwise eligible messages.

## Logs and Monitoring

The hub writes robot `LOG` messages to:

```text
log/YYYYMMDD_HHMMSS.jsonl
```

Each record contains the robot ID, opinion, available position, internal voter states, and received messages. Additional metrics are included when supplied by the robot.

The interface displays opinion bars from the latest local log file and provides a viewer for remote `tmux` output. **ONLINE** indicates that the robot's SSH port is reachable.