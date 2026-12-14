# C-Car source workspace

## Reproduce the 103 field stack · 2026-12-14

Start from an empty workspace. Follow the [host prerequisites and system dependencies](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/930067b7cac2f733cc3e096dcdaf292a092de73d/FIELD_DEPLOYMENT.md) for Ubuntu 22.04 with ROS 2 Humble, CUDA/TensorRT and an X11 desktop. Configure Git access to the private repositories first.

```bash
mkdir -p ~/c_car_ws/src && cd ~/c_car_ws
curl -fL https://raw.githubusercontent.com/Unmanned-Systems-Lab/autoware.c_car/1ebefdb4521175a61f5c4fede4c3e4da5f0a52c8/repositories/autoware.repos -o autoware.repos
echo '865265c460092427d93c6e62507c99e44cf6c7f5d8f67f2c67be15377df686e0  autoware.repos' | sha256sum -c -
vcs import src < autoware.repos
bash src/launcher/autoware_launch/build_c_car.sh
~/start_c_car.sh --vehicle-interface off
```

The last command disables the vehicle interface, handset forwarding and default automatic map writer for software checks. The ordinary `~/start_c_car.sh` enables physical CAN, .102 forwarding and stationary map handoff. Do not connect two control hosts to one vehicle. Review sensor configuration, steering and pedal calibration, CAN wiring, IP addresses and local camera credentials before using physical interfaces.

This revision includes the 103 map `b39afbbda68dbd2e` and its matching acceptance receipt, two earlier road backups, PCD, projection, INS origin, six occupancy tiles (3,308,872 frames), offline basemap, perception model, UI and both sets of pedal tables. Existing writable state is preserved. Set independent XDG_STATE_HOME and C_CAR_STATE_DIR values to check a fresh profile on an existing host. No routes, authority grants or unfinished transactions are restored automatically.

The default planner uses forward Hybrid A* after a persistent obstacle wall, then waits for standstill before changing the map. The field stack uses a 5 s trigger and an 8 m obstacle stop setting. The detour reference and turn speed are 2 km/h. The initial straight speed limit is 5 km/h. The production throttle cap is 30%. The 10% forward launch floor is conditional. The PID uses trajectory pitch. The CAN interface pairs positive pedal commands with matching emergency decisions and uses fresh INS samples for standstill checks. MPC is the default. Both `--purepersuit` and `--purepursuit` select pure pursuit.

This is an experimental field configuration with 10 m lateral tolerance. Unconfirmed cells can be present during map changes. Reverse operation and nonzero brake calibration have not been validated. Deployment tests do not demonstrate safe vehicle motion.

Use the [C-Car manifest](repositories/autoware.repos) from this repository's `c_car` branch. It pins all 34 source repositories to exact commits for ROS 2 Humble. The source snapshot in the top-level `src/` and `SOURCE_VERSIONS.repos` describe an earlier workspace.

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
| `Unmanned-Systems-Lab/autoware_launch.c_car` | `c_car` | Sensor kit, perception, operator UI, maps, stationary Hybrid A* handoff, goal snapping and CAN interface |
| `Unmanned-Systems-Lab/autoware_core.ez21` | `c_car` | Field map reload, route handling and velocity limits |
| `Unmanned-Systems-Lab/autoware_universe.ez21` | `c_car` | Path optimization, loop seam bounds, MPC, pure pursuit, longitudinal recovery, forward pedal guards and perception |
| `Unmanned-Systems-Lab/ins_driver.c_car` | `c_car` | GI5651 CAN decoder, navigation quality and localization bridge |
| `Unmanned-Systems-Lab/c_car_vehicle_description` | `main` | Vehicle model and motion limits |

### New-machine inputs

* **Perception.** Read the launcher [C-Car guide](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/c_car/README_C_CAR.md) for the sensor topics, calibration override and stationary preview. The private launcher includes the TIMOO ROS 2 driver and its matching SDK source. The live driver requires libpcap and a network interface configured for the lidar. Set the Sony camera stream URL locally. The Autoware setup artifacts supply the YOLOX ONNX model and labels; the guide lists the matching checksums. Check the lidar-to-vehicle mounting pose before relying on measured distances.
* **Localization and maps.** Set the map origin and verified installations for the target vehicle locally. The launcher seeds the archived site map and INS profile on first start. The seed omits stale map transactions from older builds. A new workstation must use the correct site and vehicle calibration. Camera credentials and live recordings are local inputs.
* **CAN vehicle interface.** The field launcher selects the production CAN interface by default. Use `--vehicle-interface off` on a workstation without the chassis. See the [vehicle interface bench manual](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/c_car/vehicle/c_car_vehicle_launch/c_car_vehicle_launch/docs/CAN_INTERFACE_BENCH.md) for a manually selected bench session.
* **Map handoff.** The field node and recorder use the launcher sources in `dubins8/`. See the [runtime notes](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/930067b7cac2f733cc3e096dcdaf292a092de73d/dubins8/README.md).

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
