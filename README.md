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
