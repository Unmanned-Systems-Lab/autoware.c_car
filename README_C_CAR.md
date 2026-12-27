# C-Car source workspace

## C-Car terrain preview on R100q

This development branch adds an opt-in [terrain preview](https://github.com/Unmanned-Systems-Lab/autoware_traversability/tree/1905ec3f2e7cd8714079d322c35b8796ac531cfe) for TIMOO and the INS bridge. The underlying C-Car release is dated 2026-12-20. The field controller variants installed separately on the vehicle are outside the manifest. The terrain nodes only publish maps and diagnostics. The LiDAR extrinsics, motion distortion, INS height convention and model transfer to this vehicle need field validation.

The rolling elevation map covers 30 m by 30 m at 4 cm resolution. The separate 5 Hz local view of the global map covers 10 m by 10 m. Only measured cells are shown. The interactive field UI offers a global elevation layer in the live top view. Open **实时视图** with terrain mapping active. **全局高程图** is enabled on entry. In point cloud mode the visible layer fetches a compressed window around the vehicle at most every two seconds. The field stack checks the live INS origin against the driver profile and keeps mapping through road edits in the same frame. An origin or profile change requires a restart. The optional AUTO load recorder requires the existing field journal and separate installation.

The live view uses **540p 推流** exclusively. The vehicle combines selected layers (including obstacle points and terrain) into H.264 video at up to 5 fps. The viewer clears stale images and automatically reconnects with delays capped at five seconds. Use a browser with MediaSource, H.264 and requestVideoFrameCallback support. The embedded **接管**, **AUTO** and **STOP** buttons use the map page’s existing access checks and control state. Opening the view sends no drive commands. The standalone view has no drive controls. Use **故障码表** to search the 15 fault codes. The embedded view reads the latest disengagement and related diagnostics from the optional field AUTO journal when available. For bandwidth, estimated display age and CPU/GPU measurements see the [AUTO load guide](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/61f901317daea42881f3b3f473d05329fd1cdea8/tools/auto_load/README.md).

Install python3-venv before building. The build installs CuPy and CUDA PyTorch into an isolated interpreter. To compile without installing GPU wheels, set C_CAR_SETUP_TRAVERSABILITY=0 and run the terrain dependency script before enabling the preview. The commands below keep any existing home launcher unchanged.

Use an empty workspace. Check the [host prerequisites](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/61f901317daea42881f3b3f473d05329fd1cdea8/FIELD_DEPLOYMENT.md), including access to the private repositories. The reference system uses Ubuntu 22.04, ROS 2 Humble, CUDA 12.8, TensorRT and X11. On a new host install the documented rosdep dependencies after importing the sources and before building.

```bash
mkdir -p ~/c_car_ws/src && cd ~/c_car_ws
curl -fL https://raw.githubusercontent.com/Unmanned-Systems-Lab/autoware.c_car/feature/c-car-traversability/repositories/autoware.repos -o autoware.repos
echo '88f6bd739a2e496c94107cd61184108af734fb1f9dd7ef4cd4dcde030de61ab4  autoware.repos' | sha256sum -c -
vcs import src < autoware.repos
C_CAR_INSTALL_ENTRY=0 bash src/launcher/autoware_launch/build_c_car.sh
bash src/launcher/autoware_launch/start_c_car.sh --vehicle-interface off --traversability on --check
```

The last step checks the installed software without launching the control stack. For a desktop preview use `bash src/launcher/autoware_launch/start_c_car.sh --vehicle-interface off --traversability on`. Without arguments the field launcher starts physical CAN and .102 forwarding. Use only one control host. Verify calibration, RTK reference, CAN, the site map, speed limits, independent emergency stop and human takeover before operation. Keep people clear of the test area. Earlier moving-target replay showed clearance below 20 cm. This software has no field acceptance for interaction with pedestrians.

Default operation uses native local avoidance, MPC, GPU LiDAR clusters at 0.25 m with 0.12 m voxels, polygon footprints and velocity output for UNKNOWN objects. Planning widens each side by 5 m, retains the 8 m stop setting and 0.20 m collision margin, and checks 1.5 m trajectory shifts. R101 is an offline experiment. The legacy `--avoidance lanelet` profile has separate map approval requirements.

The default road is the SE17/NW20 loop with SHA256 `46755f1ea25166d23e9239880415b1c39c9de5bdda53f5a2f835938a56cfa72a`. Back up existing state and locally edited roads before first start. The launcher includes the point cloud, projection, INS origin, global grid snapshot, model files, offline basemap and accelerator/brake calibration. Configure camera credentials locally. The [sidecar recorders](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/61f901317daea42881f3b3f473d05329fd1cdea8/tools/field_recorders/README.md) require separate opt-in.

Use the [C-Car manifest](repositories/autoware.repos) from this repository's `feature/c-car-traversability` branch. It pins all 35 source repositories to exact commits for ROS 2 Humble. The source snapshot in the top-level `src/` and `SOURCE_VERSIONS.repos` describe an earlier workspace.

## Import and check the sources

On Ubuntu 22.04 with Git, vcstool and read access to the organization's private repositories:

```bash
git clone --branch c_car https://github.com/Unmanned-Systems-Lab/autoware.c_car.git
cd autoware.c_car
mkdir -p workspace/src
vcs import --recursive workspace/src < repositories/autoware.repos
cd workspace
colcon list --base-paths src --names-only | grep -E '^(c_car_|ins_driver_c_car$)'
git -C src/launcher/autoware_launch log -1 --oneline
git -C src/universe/autoware_universe log -1 --oneline
```

Start with an empty `workspace/src`. Keep build, install and log outputs under `workspace/` and run colcon there. On a new machine install the project's Humble development environment with `setup-dev-env.sh`. A source import does not start any ROS nodes. Capture the exact revisions of an imported workspace with `vcs export --exact src` from `workspace/`.

| Source repository | Branch | C-Car components |
| --- | --- | --- |
| `Unmanned-Systems-Lab/autoware_launch.c_car` | `c_car` | Sensor kit, perception, operator UI, maps, native local avoidance and optional stationary Hybrid A* handoff, goal snapping and CAN interface |
| `Unmanned-Systems-Lab/autoware_core.ez21` | `c_car` | Field map reload, route handling and velocity limits |
| `Unmanned-Systems-Lab/autoware_universe.ez21` | `c_car` | Path optimization, loop seam bounds, MPC, pure pursuit, longitudinal recovery, forward pedal guards and perception |
| `Unmanned-Systems-Lab/ins_driver.c_car` | `c_car` | GI5651 CAN decoder, navigation quality and localization bridge |
| `Unmanned-Systems-Lab/c_car_vehicle_description` | `main` | Vehicle model and motion limits |

### New-machine inputs

* **Perception.** Read the launcher [C-Car guide](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/c_car/README_C_CAR.md) for the sensor topics, calibration override and stationary preview. The private launcher includes the TIMOO ROS 2 driver and its matching SDK source. The live driver requires libpcap and a network interface configured for the lidar. Set the Sony camera stream URL locally. The field bundle includes the YOLOX ONNX model, labels and checksums. Check the lidar-to-vehicle mounting pose before relying on measured distances.
* **Localization and maps.** Set the map origin and verified installations for the target vehicle locally. The launcher seeds the archived site map and INS profile on first start. The seed omits stale map transactions from older builds. A new workstation must use the correct site and vehicle calibration. Camera credentials and live recordings are local inputs.
* **CAN vehicle interface.** The field launcher selects the production CAN interface by default. Use `--vehicle-interface off` on a workstation without the chassis. See the [vehicle interface bench manual](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/c_car/vehicle/c_car_vehicle_launch/c_car_vehicle_launch/docs/CAN_INTERFACE_BENCH.md) for a manually selected bench session.
* **Map handoff.** Only the optional map-changing mode uses the launcher sources in `dubins8/`. See the [runtime notes](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/61f901317daea42881f3b3f473d05329fd1cdea8/dubins8/README.md).

## Historical overlay and simulation notes

The following legacy development layout is separate from the deployment above. A fresh field build does not use these home directories.

### Existing-base overlay

On the development machine, `~/autoware.repos_workspace/install` supplies the previously built Autoware packages. The separate `~/c_car_workspace` supplies the new description, sensor kit, launch packages and visualization bridge. Build that overlay against the existing base, then verify its package resolution:

```bash
source ~/autoware.c_car_dependencies/setup.bash
source ~/autoware.repos_workspace/install/setup.bash
cd ~/c_car_workspace
colcon build --packages-select \
  c_car_vehicle_description c_car_vehicle_launch \
  c_car_sensor_kit_description c_car_sensor_kit_launch ins_driver_c_car autoware_launch \
  --allow-overriding autoware_launch --symlink-install
source install/setup.bash
ros2 pkg prefix c_car_vehicle_description
ros2 pkg prefix c_car_vehicle_launch
ros2 pkg prefix c_car_sensor_kit_description
ros2 pkg prefix c_car_sensor_kit_launch
ros2 pkg prefix ins_driver_c_car
ros2 pkg prefix autoware_launch
~/autoware.c_car-c_car/start_planning_simulation.bash
```

The six prefixes should resolve under `~/c_car_workspace/install`. The helper explicitly loads the dependencies, the base install, and then the new overlay. `AUTOWARE_BASE_WS` and `AUTOWARE_WS` override those workspace paths; `MAP_PATH` or the first argument selects another map. `VEHICLE_MODEL` and `SENSOR_MODEL` default to `c_car_vehicle` and `c_car_sensor_kit`, with no automatic model selection.

The helper defaults to ROS domain `188` and localhost-only discovery to isolate it from the earlier simulation on domain `187`. Its CycloneDDS profile is copied unchanged from that simulation. RViz loads `config/planning_simulation/c_car.rviz`, with the robot visible at alpha 1, a transient-local robot-description subscription, and the left Control panel visible. Set `RVIZ=false` for a headless launch.

## GI5651 GNSS/INS

Planning simulation explicitly disables `launch_ins_driver` and `launch_ins_localization_bridge` when it includes the main launch. It continues to use simulated localization; starting the ring-map helper does not open a real CAN receiver. The general Autoware entry point retains passive INS reception in its real-localization mode, with the localization bridge disabled by default. The planning auxiliary publishers and freespace coordinator are installed by `autoware_launch`, so they do not require the old INS package.

After sourcing the base and c_car overlays above, inspect only the real receiver with:

```bash
ros2 launch autoware_launch ins_localization_component.launch.xml
```

This component defaults to `launch_ins_driver=true`, `launch_ins_localization_bridge=false`, and loads `ins_driver_c_car/config/driver.yaml`. The configured interface is `can0`; it must already be configured at the receiver's bitrate. The receiver does not configure the CAN interface or transmit control frames. This command starts real CAN reception, not the Autoware full stack.

Use one parameter file for the receiver and the optional bridge:

```bash
cp "$(ros2 pkg prefix ins_driver_c_car)/share/ins_driver_c_car/config/driver.yaml" /tmp/c_car-ins.yaml
ros2 launch autoware_launch ins_localization_component.launch.xml \
  ins_driver_param_path:=/tmp/c_car-ins.yaml
```

Both nodes load their sections from that file. Empty optional launch overrides preserve the YAML values, including measured mounting parameters and quality settings. The main `autoware.launch.xml` forwards the same `ins_driver_param_path` and `launch_ins_localization_bridge` arguments. The map UI uses the new `ins_driver_c_car` node and configuration keys; saving a reference origin preserves the other driver settings and does not confirm a navigation Flag, units, or axes.

The INS driver uses `0x4B` and `0x5B` for nominal navigation, with a time-limited inertial fallback for `0x45` and `0x55` until a fresh valid attitude arrives. Fresh data, axle and IMU conventions, the INS mounting transform and the map alignment have separate checks. Configure the reference origin for the current site, verify the mounting parameters and use the driver's diagnostics to confirm which outputs are valid.

```bash
ros2 topic echo /sensing/ins/quality --once
ros2 topic echo /sensing/ins/raw_nav_sat_fix --once
ros2 topic echo /sensing/imu/imu_raw --once
```

The optional Autoware bridge is enabled with `launch_ins_localization_bridge:=true`. Enabling its process does not make localization valid: fresh driver quality, valid odometry, measured extrinsics and verified map-origin alignment are still required by the YAML policy. Missing or expired quality prevents trusted localization and TF and returns the initialization state to uninitialized. Keep these confirmations unset until the corresponding measurements and device definitions are available.

## Model and visualization

The source model is `base3`, with wheelbase `L = 1.98 m` and overall length `3.74 m`. The c_car visualization node publishes all ten model joint states, so this overlay does not require `joint_state_publisher`. The bridge animates the displayed model from simulated status; it does not command hardware. Planning and control in this launch operate on the software simulator.

Use RViz's initial-pose and goal tools, then Autoware Control / Auto, to test the ring-map planning simulation. Source the same overlays and set `ROS_DOMAIN_ID=188`, `ROS_LOCALHOST_ONLY=1`, and the helper's `CYCLONEDDS_URI` in any separate inspection shell. `ros2 topic echo /joint_states --once` should show the model's ten joints.
