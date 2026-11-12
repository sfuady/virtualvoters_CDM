# Collective Decision-Making with a Few Robots

Code accompanying the paper **"Collective Decision-Making with a Few Robots"**.

## Repository structure
This repository contains three components used in the study: robot simulations in ARGoS, physical robot experiments using TurtleBots, and a stochastic model based on a chemical reaction network (CRN) simulated using the Gillespie algorithm.

| Folder | Contents |
| --- | --- |
| [`argos_sim/`](argos_sim/) | Robot simulations using ARGoS. |
| [`real_robot/`](real_robot/) | Physical robot experiments using TurtleBots. |
| [`stochastic_model/`](stochastic_model/) | Chemical reaction network (CRN) model simulated using the Gillespie algorithm. |


# ARGoS Simulations

The simulations study collective decision-making in a robot swarm, where each robot has a configurable number of internal voters.

## Running the Code  

### Prerequisites  
Before running the simulations, you need to install [ARGoS](https://github.com/ilpincy/argos3).  

### Compilation  
To compile the project, follow these steps:

1. **Create and enter the build directory**  
   First, create a `build` directory (if it doesn't already exist) and navigate into it:  
   ```sh
   mkdir -p build && cd build
    ```
2. **Configure the build system**  
   Use `cmake` to configure the project and generate the necessary build files:  
   ```sh
   cmake ..
    ```
3. **Compile the project**  
   Run `make` to compile the project using the generated build files:  
   ```sh
   make
    ```
4. **Return to the root directory**  
   After the build is complete, return to the project's root directory.

### Running a Simulation  
To run a simulation, execute the appropriate configuration file:
```sh
  argos3 -c experiments/CDM_config.argos
  ```

### Configuration

Edit `experiments/CDM_config.argos` to adjust the simulation parameters, e.g.:

| Setting | Description |
| --- | --- |
| `num_brain` | Number of voters per robot. |
| `quantity` in the robot `<entity>` element | Number of robots. |
| `items` in the `<CDM>` element | Number of black tiles. |


# Stochastic Model

The script `multi_CDM_stochastic.py` models collective decision-making in a robot swarm using a chemical reaction network and the Gillespie algorithm. Each robot carries multiple internal voters supporting either opinion A (i.e. white is dominant) or B (i.e. black is dominant).

The model tracks voters in dissemination and exploration states and measures decision time and the probability of reaching consensus on opinion A.

## Prerequisites

Install Python 3 and the required packages:

```sh
python3 -m pip install numpy pandas matplotlib
```

## Running the Model

From `stochastic_model/`, run:

```sh
python3 multi_CDM_stochastic.py --metric both
```

The `--metric` option controls which heatmaps are displayed:

| Value | Heatmaps |
| --- | --- |
| `time` | Mean simulation stopping time. |
| `accuracy` | Percentage of runs reaching consensus on A. |
| `both` | Both heatmaps. |

Omit `--metric` to run the simulations and save results without displaying heatmaps.

## Configuration

Edit the parameters in `main()`:

| Parameter | Default | Description |
| --- | --- | --- |
| `n_r_list` | 1–20 | Numbers of robots to test. |
| `n_i_list` | 1–20 | Numbers of voters per robot to test. |
| `rho_a`, `rho_b` | `1.0`, `0.85` | Opinion parameters defining dissemination exit rates: `1 / (rho * g)`. |
| `g` | `100` | Dissemination time scale. |
| `sigma` | `0.01` | Rate of returning from exploration to dissemination. |
| `reps` | `100` | Runs per parameter combination. |
| `max_time` | `1e5` | Simulation time limit. |
| `threshold` | `1.0` | Fraction supporting A required to classify a decision as correct. |

Simulations stop at full consensus or the time limit; `threshold` affects outcome classification only.

## Results

Results are appended to `gill_result.csv` in the current working directory:

| Column | Description |
| --- | --- |
| `n_r` | Number of robots. |
| `n_i` | Voters per robot. |
| `rep` | Run index, starting at zero. |
| `t` | Simulation stopping time, rounded to an integer. |
| `cr` | Final percentage of voters supporting A, rounded to an integer. |

Existing robot–voter combinations are skipped on subsequent runs. Rename or remove the CSV before running with different model parameters.


# Real Robot Experiments

Robot behavior runs locally through ROS 2 nodes, while a central computer manages the fleet, relays messages based on Vicon positions, and records experiment data.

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