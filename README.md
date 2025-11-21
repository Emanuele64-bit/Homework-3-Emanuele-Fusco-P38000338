# Homework 3: Fly your drone
:construction_worker: **Claudia Adamo**, *P38000357*

:construction_worker: **Emanuele Fusco**, *P380000338*

:construction_worker: **Giacomo Ricco**, *P380000354*

:construction_worker: **Francesco Romano**, *P38000363*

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
