# Homework 3: Fly your drone
:construction_worker: **Claudia Adamo**, *P38000357*

:construction_worker: **Emanuele Fusco**, *P380000338*

:construction_worker: **Francesco Romano**, *P38000363*

:construction_worker: **Giacomo Ricco**, *P380000354*

## Fly your drone
Navigate to the **PX4** folder and run the following command to spawn the drone in **Gazebo**:
```sh
make px4_sitl gz_fyd
```

Outside the container, launch **QGroundControl** and wait until the drone shows as **Ready to Fly**.
Then, in the PX4 terminal, run:
```sh
commander takeoff
```

## Force land
Build all the need packages:
```sh
colcon build --packages-select px4_msgs force_land
. install/setup.bash
```
In a new terminal, go inside `ros2_ws/src` and create the bridge:
```sh
. DDS_run.sh
```
Open another shell and run the following node:
```sh
ros2 run force_land force_land
```
Now, if the drone reaches an altitude greater than 20m, it will go down but if you retake the control it will never reactivate the emergency.
### Bag play
To visualize the plot of the recored scene, build the the package of the node devoted to re-publishing ENU z coordinate and then run it:
```sh
colcon build --packages-select enu_publisher
. install/setup.bash
ros2 run enu_publisher enu_publisher_node
```
In another terminal, run `rqt_plot`:
```sh
ros2 run rqt_plot rqt_plot
```
Select `/ENU_z/data` and `/fmu/out/manual_control_setpoint/throttle` and play the bag in another terminal:
```sh
ros2 bag play fyd_subset/
```
