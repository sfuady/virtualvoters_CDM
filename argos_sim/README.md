# ARGoS Simulations

This folder contains the ARGoS simulation code used in the paper **"Collective Decision-Making with a Few Robots"**. The simulations study collective decision-making in a robot swarm, where each robot has a configurable number of internal voters.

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