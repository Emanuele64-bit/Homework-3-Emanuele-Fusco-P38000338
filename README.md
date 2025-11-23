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
Then, in the PX4 terminal, do:
```sh
commander takeoff
```
to make the drone fly and go around the map.

## Force land
Build all the needed packages:
```sh
colcon build --packages-select px4_msgs force_land
. install/setup.bash
```
In a new terminal, go inside `ros2_ws/src` and create the bridge:
```sh
. DDS_run.sh
```
Start a new simulation with the drone **Ready to Fly** on the ground and, by opening another shell, run the following node:
```sh
ros2 run force_land force_land
```
Now, if the drone starts to fly, when it reaches an altitude greater than **20m**, it will land, but if you retake the control and make it go up and violate the threshold again, it will never reactivate the emergency anymore and, therefore, it will hold its position.
### Bag File
To visualize the result recorded in the bag file:
1. build the the package of the node devoted to re-publish the z coordinate with ENU convention and run it:
>```sh
>colcon build --packages-select enu_publisher
>. install/setup.bash
>ros2 run enu_publisher enu_publisher_node
>```
2. in another terminal, run `rqt_plot` as shown below:
>```sh
>ros2 run rqt_plot rqt_plot
>```
3. add `/ENU_z/data` and `/fmu/out/manual_control_setpoint/throttle` in the plot;
4. play the bag in a new terminal as follows:
>```sh
>ros2 bag play fyd_subset/
>```

## Trajectory set point
Build the `offboard_rl` package:
```sh
colcon build --packages-select offboard_rl
. install/setup.bash
```
Restart the simulation again with the bridge activated through the `DDS_run.sh` script and follow the drone. In a new terminal, connect to the container and run the `trajectore_planner` node:
```
ros2 run offboard_rl trajectory_planner
```
>:mag: **Note:** Be sure that the drone is **Ready To Fly** and the `uxrce_dds_client` has created the topics successfully.

While the trajectory is executed, you should see the drone going up by **5m** and drawing a penthagon on the **xy** plane. It can be clearly seen through the `QGroundControl` application by means of a map's zoom. Inside the report you can find the link to the video we made.
