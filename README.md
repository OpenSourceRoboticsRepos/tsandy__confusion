# ConFusion

Sensor fusion for complex robotic systems using nonlinear optimization.

Please find the documentation [here](https://tsandy.bitbucket.io/confusion).

# Installation

## Dependencies

Install ceres, e.g. with `ceres_catkin`:

```
git clone https://github.com/ethz-asl/ceres_catkin.git
catkin build ceres_catkin
```

Some dependencies are also defined in the `rosinstall` file:
```
git clone https://hermannsblum@bitbucket.org/tsandy/confusion.git
wstool merge confusion/dependencies.rosinstall  # optional for wstool
```

## ConFusion

```
catkin build confusion
```

# Run

To run the `multi_sensor_node` and fuse multiple modalities, first create a config file, following the examples in `confusion/config`. Then, run the node with
```
roslaunch confusion multi_sensor.launch config_file_path:="config/<your config here>"
```
The path to the config may be an absolute path or a path relative to the confusion package folder.
