# Webots Thymio Odometry

This project explores differential-drive odometry and coordinate transformations using a simulated Thymio robot in Webots. It was developed as practical coursework in the M2 SETI programme at Université Paris-Saclay.

## Contents

- `controllers/odometry/odometry.py`: keyboard control, pose estimation, comparison with the Webots supervisor reference, plots and CSV export.
- `controllers/target_coordinates/target_coordinates.py`: target coordinates, distance and angle in the robot's local frame.
- `images/`: screenshots of experimental results.

## Model

The controllers integrate commanded wheel velocities using a wheel radius of 0.021 m and a wheel separation of 0.108 m. With wheel displacements `dl` and `dr`, the distance is `(dl + dr) / 2` and the heading change is `(dr - dl) / L`. The pose is updated using the heading at the midpoint of the step. The simulation uses the XY ground plane.

For a target offset `(dx, dy)` and robot heading θ, the local coordinates are `xl = cos(θ) dx + sin(θ) dy` and `yl = -sin(θ) dx + cos(θ) dy`. Distance and angle are computed with `hypot` and `atan2` respectively in mathematical terms.

## Running in Webots

Use a compatible Thymio world configured with the robot as a Supervisor, motors named `motor.left` and `motor.right`, and an XY ground plane. The world is not included in this repository. Add the desired controller folder to your Webots project and select it for the robot. Python and Matplotlib must be available to Webots for the odometry controller.

Use the arrow keys to drive and `S` to stop. In the odometry controller, `F` exports measurements and plots to the controller working directory. In the target controller, change `xd` and `yd` to choose a destination. This controller calculates the relative target; it does not drive to it automatically.

The odometry uses motor velocity commands rather than measured wheel encoder increments. Errors therefore accumulate and the supervisor position is used as a simulation reference. Wall plotting depends on the world's nodes and was not validated; plotting behaviour may require adjustment for a different world.

## Experimental results

In one recorded run, the final position error was 19.81 cm and the reported RMSE was 13.27 cm. RMSE includes samples recorded while the simulation continues, including at rest. Results depend on the path and simulation conditions.

![Odometry and reference results](images/page3_1_X15.png)

![Localization error results](images/page4_1_X18.png)

![Target coordinates results](images/page5_1_X21.png)
