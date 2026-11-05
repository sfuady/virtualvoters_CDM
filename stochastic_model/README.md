# Stochastic Model

This folder contains the stochastic model used in the paper **"Collective Decision-Making with a Few Robots"**. The script `multi_CDM_stochastic.py` models collective decision-making in a robot swarm using a chemical reaction network and the Gillespie algorithm. Each robot carries multiple internal voters supporting either opinion A or B.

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