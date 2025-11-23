# Homework 3: Fly your drone
:construction_worker: **Claudia Adamo**, *P38000357*

:construction_worker: **Emanuele Fusco**, *P380000338*

:construction_worker: **Francesco Romano**, *P38000363*

:construction_worker: **Giacomo Ricco**, *P380000354*

## Fly Your Drone
Run the new container and navigate to the **PX4** folder. Therefore, execute the following command to spawn the drone **fyd** in **Gazebo**:
```sh
make px4_sitl gz_fyd
```
Once it is spawned, right click on the `fyd_0` inside the `Entity Tree`, go to `Follow Options` and select `Follow`.
Open a new terminal, launch **QGroundControl** with:
```sh
.\QGroundControl-x86_64.AppImage
```
and wait until the drone shows as **Ready to Fly**.
to make the drone fly and able to go around the map, in the PX4 terminal, i.e. the one we started at the beginning, write:
```pxh
commander takeoff
```
While the drone is flying, if you want it to land, write:
```pxh
commander land
```

## Force land
Build all the needed packages in a new terminal connected to the container:
```sh
colcon build --packages-select px4_msgs force_land
. install/setup.bash
```
In an another terminal connected to the container, go inside the folder containing `DDS_run.sh` and create the bridge with:
```sh
. DDS_run.sh
```
Start a new simulation as seen before with the drone **Ready to Fly** on the ground and, by opening another shell connected to the container, source the workspace and run the `force_land` node:
```sh
. install/setup.bash
ros2 run force_land force_land
```
Now, if the drone starts to fly, when it reaches an altitude greater than **20m**, it will execute the landing operation, but if you retake the control and make it go up and violate the threshold again, it will never reactivate the emergency and, therefore, it will hold its position when released.
### Bag File
To visualize the result recorded in the bag file, go inside the `/ros2_ws` folder and:
1. build the the package of the node devoted to re-publish the `z` coordinate with **ENU** convention. Hence, run it:
>```sh
>colcon build --packages-select enu_publisher
>. install/setup.bash
>ros2 run enu_publisher enu_publisher_node
>```
2. in another terminal connected to the container, run `rqt_plot`:
>```sh
>ros2 run rqt_plot rqt_plot
>```
3. add `/ENU_z/data` and `/fmu/out/manual_control_setpoint/throttle` in the plot;
4. play the bag in a new connected terminal as follows:
>```sh
>ros2 bag play fyd_subset/
>```

## Trajectory set point
Inside a new terminal connected to the container, build the `offboard_rl` package inside the `/ros2_ws` folder:
```sh
colcon build --packages-select offboard_rl
. install/setup.bash
```
Restart the simulation again with the bridge activated through the `DDS_run.sh` script and follow the drone. In a new terminal, connect to the container and run the `trajectory_planner` node:
```
ros2 run offboard_rl trajectory_planner
```
>:mag: **Note:** Before starting this node, be sure that the drone is **Ready To Fly** and the `uxrce_dds_client` has created the topics successfully.

While the trajectory is executed, you should see the drone going up by **5m** and drawing a pentagon on the **xy** plane. It can be clearly seen through the `QGroundControl` application by means of a map's zoom. Inside the report you can find the link to the video we made.
