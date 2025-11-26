# Homework 3: Fly your drone
:construction_worker: **Claudia Adamo**, *P38000357*

:construction_worker: **Emanuele Fusco**, *P380000338*

:construction_worker: **Giacomo Ricco**, *P380000354*

:construction_worker: **Francesco Romano**, *P38000363*

## Setting up
Once you have done the `git clone`, you will see 6 folders and 4 files including the README.md. Starting frome the files:
* put **dds_topics.yaml** inside `/PX4-Autopilot/src/modules/uxrce_dds_client`
* put **2244_gz_fyd** and **CMakeLists.txt** inside `/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes`
Proceding with the folders:
* put `/fyd` inside `/PX4-Autopilot/Tools/simulation/gz/models`
* put `/enu_publisher`, `/force_land`, `/fyd_subset`, `/offboard_rl` and `/plot` in the image fold with all the packages.

## Fly Your Drone
Open a new terminal and launch **QGroundControl** with:
```sh
./QGroundControl-x86_64.AppImage
```
In another terminal, run the container and navigate to the **PX4-Autopilot** folder. Therefore, execute the following command to spawn the drone **fyd** in **Gazebo**:
```sh
make px4_sitl gz_fyd
```
Once it has spawned, right-click on the `fyd_0` inside the `Entity Tree`, go to `Follow Options` and select `Follow`. Wait until the drone shows as **Ready to Fly**.
To make the drone take off and fly around the map, use the takeoff button in Qgroundcontrol or go back to the PX4 terminal (the one started at the beginning) and write:
```pxh
commander takeoff
```
While the drone is flying, if you want it to land, type:
```pxh
commander land
```

## Force land
Build and source all the required packages in a new terminal connected to the container as follows:
```sh
colcon build --packages-select px4_msgs force_land
. install/setup.bash
```
Go inside the folder containing `DDS_run.sh` and create the bridge between ROS2 and PX4 with:
```sh
. DDS_run.sh
```
>:mag: **Note**: Do not close this terminal as the bridge will be used until the end.

In an another terminal connected to the container, start a new simulation as seen before with the `make` command, with the drone **Ready to Fly** on the ground. Then, in another shell connected to the container, source the workspace and run the `force_land` node:
```sh
. install/setup.bash
ros2 run force_land force_land
```
Now, if the drone starts flying and reaches an altitude greater than **20 m**, it will automatically execute a landing procedure. However, if you take manual control, climb above the threshold again, and then release control, the emergency will not be reactivated: the drone will simply hold its position.
### Bag File
To visualize the result recorded in the bag file, go inside the `/ros2_ws` folder and:
1. build the the package of the node devoted to re-publish the `z` coordinate with **ENU** convention, and then run it:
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
4. be sure to close the Gazebo simulation of the drone;
5. play the bag in a new connected terminal as follows inside the `/ros2_ws/src` folder:
>```sh
>. install/setup.bash
>ros2 bag play fyd_subset/
>```

## Trajectory set point
Inside a new terminal connected to the container, build the `offboard_rl` package inside the `/ros2_ws` folder:
```sh
colcon build --packages-select offboard_rl
. install/setup.bash
```
Restart the simulation again with the `make` command and the bridge activated through the `DDS_run.sh` script, then follow the drone. In a new terminal, connect to the container and run the `trajectory_planner` node:
```
. install/setup.bash
ros2 run offboard_rl trajectory_planner
```
>:mag: **Note:** Before starting this node, be sure that the drone is **Ready To Fly** and the `uxrce_dds_client` has successfully created all the topics.

While the trajectory is executed, the drone should climb to **5m** and draw a pentagon on the **xy** plane. It can be clearly seen through the `QGroundControl` application by means of a map's zoom. In the report you can find the link to the video we made.
### XY plane plot
Open a new terminal connected to the container, and run `plotjuggler`:
```sh
ros2 run plotjuggler plotjuggler
```
Inside the application click on `Start` button on the left side and add the topic `/fmu/out/vehicle_local_position`. After selecting `Ok`, it will appear inside the `Timeseries List`. Set the `Buffer` size to `100` and re-run the trajectory as seen before. Once the trajectory is complete, check the `CSV Exporter` box: a new window will be opened. Select `first` and `last` as `Start time` and `End time`, respectively. Then click on the `File` button in order to `Export Data Range` and save the file as `data.csv` inside the `/plot` folder.
We added the `/scripts` folder inside the `/offboard_rl` package: this contains the Python script we used to plot the trajectory recorded in the `data.csv` file (also included in this repository).
Hence, close `plotjuggler`, go inside `/scripts` and execute:
```sh
python3 plot_node.py
```
It should display the pentagon in the **xy** plane.
>:mag: **Note:** The node requires the `pandas` Python library. If it is not installed, use:
>```sh 
>pip install pandas
>```
