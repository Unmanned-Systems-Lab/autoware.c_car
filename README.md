# Autoware C-Car

The C-Car stack uses ROS 2 Humble on Ubuntu 22.04. This branch tracks the field vehicle's launch, perception, planning, localization and CAN interface sources through [repositories/autoware.repos](repositories/autoware.repos).

## 103 整栈部署 · 2026-12-14

请使用空工作区。新机器需先准备 Ubuntu 22.04、ROS 2 Humble、Autoware 系统依赖、CUDA/TensorRT、图形桌面和私有仓库读取权限。按[主机准备与依赖](https://github.com/Unmanned-Systems-Lab/autoware_launch.c_car/blob/930067b7cac2f733cc3e096dcdaf292a092de73d/FIELD_DEPLOYMENT.md)安装依赖后执行以下命令。最后一行用于检查软件，车辆接口和遥控转发关闭。

```bash
mkdir -p ~/c_car_ws/src && cd ~/c_car_ws
curl -fL https://raw.githubusercontent.com/Unmanned-Systems-Lab/autoware.c_car/1ebefdb4521175a61f5c4fede4c3e4da5f0a52c8/repositories/autoware.repos -o autoware.repos
echo '865265c460092427d93c6e62507c99e44cf6c7f5d8f67f2c67be15377df686e0  autoware.repos' | sha256sum -c -
vcs import src < autoware.repos
bash src/launcher/autoware_launch/build_c_car.sh
~/start_c_car.sh --vehicle-interface off
```

构建安装的普通入口为 `~/start_c_car.sh`。不加参数会开启实车 CAN、.102 遥控转发及混合 A* 停稳换图。现场需先核对硬件、网络、地图和标定，确保只有一台控制主机。相机登录信息留在本机。默认 MPC，可选 `--purepersuit`。

本次清单固定 34 个提交。包含 103 当前地图 `b39afbbda68dbd2e` 及对应换图记录、旧图和左绕图备份、点云、全局栅格、INS、离线底图、感知模型、新旧踏板表、纵向 PID 与低速 CAN 修正。新工作区保留已有用户状态。详见[部署及版本说明](README_C_CAR.md)。

## Historical Scout source snapshot


Autoware Humble source snapshot adapted from EZ21 for AgileX Scout, using the
local ELE Scout vehicle assembly, RoboSense RSHELIOS and Fixposition interfaces.
The original verified EZ21 workspace is not modified.

## Build

```bash
git clone git@github.com:Unmanned-Systems-Lab/autoware.scout.git
cd autoware.scout
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
./build_scout.bash
source setup_env.bash
```

Target: Ubuntu 22.04, ROS 2 Humble. Full Autoware dependencies include
CUDA/TensorRT and platform-specific libraries; rosdep alone may not supply these.
The checked-in setup scripts/manifests provide dependency references.
`src` contains the source snapshot: **do not run vcs import over it**.
`SOURCE_VERSIONS.repos` records provenance, not Scout modifications.
Build outputs, downloaded dependencies and maps are not committed.

### Separate ELE Scout Dependency

ELE Scout is maintained in its own repository, not copied into Autoware:
`git@github.com:multimeters/ele_scouts_kit.git`.
`repositories/scout-external.repos` pins its matching source commit. Once that
commit is published and accessible, import into a sibling workspace, not `src`:

```bash
mkdir -p ../scout_dependencies
vcs import ../scout_dependencies < repositories/scout-external.repos
```

Build ELE separately following its README. `start_scout_ht.bash` prefers the
installed `../scout_dependencies/ele_scouts_kit`, or accepts an explicit
`SCOUT_HT_ELE_WORKSPACE`; the existing local deployment remains a fallback.
The ordinary Autoware launch does not require the optional HT dependency.
Importing/building this dependency does not start its chassis or sensor drivers.

Local incremental build against an already built matching EZ21 workspace:

```bash
SCOUT_UNDERLAY=/mnt/nvme0n1/autoware.ez21/install ./build_scout.bash \
  --packages-select ugv_sdk scout_msgs scout_base scout_autoware_interface \
  scout_vehicle_description scout_vehicle_launch scout_sensor_kit_description \
  scout_sensor_kit_launch fpsdk_common fpsdk_ros2 fixposition_driver_lib \
  fixposition_driver_msgs rtcm_msgs fixposition_driver_ros2 ins_driver_ez21 \
  autoware_launch autoware_smart_mpc_trajectory_follower \
  --allow-overriding ins_driver_ez21 autoware_launch autoware_smart_mpc_trajectory_follower
```

Overlay mode requires the underlay to remain installed. Local adaptation testing
uses this mode, not a fresh standalone full-stack build.

## Run

For the local launch command and UI address, see [SCOUT_STARTUP.md](SCOUT_STARTUP.md).
For release branches, tags and validation limits, see [RELEASE_NOTES.md](RELEASE_NOTES.md).
The optional, observation-only costmap/HT fusion is described in
[SCOUT_HT_STARTUP.md](SCOUT_HT_STARTUP.md); it does not replace planner inputs.

Standalone Scout UI (local browser only; does not start Autoware, sensors, or chassis):

```bash
SCOUT_UI_ROS_DOMAIN_ID=187 ./run_scout_ui.sh
# http://127.0.0.1:8092/index.html
```

Use the same ROS domain and Fast DDS settings for the Scout stack. The standalone
launcher keeps vehicle actions disabled. The UI reads Fixposition LLH from
`/fixposition/odometry_llh`, Fixposition status from `/fixposition/fpa/odomstatus`,
and map-frame speed/pose from `/localization/kinematic_state`. It only shows
map-frame pose and speed when Fixposition reports a recent global initialization
and GNSS fix. The old CAN INS origin control is unavailable. The UI's "Generate
Scout map" action reads the current `FP_ECEF -> FP_ENU0` transform only with a
recent global initialization and GNSS fix. It writes a new map under
`src/launcher/autoware_launch/ui/generated_maps/scout_fp_enu0_*` and, when the
vehicle is stationary in STOP with Autoware control disabled, switches the
running Lanelet2 and pointcloud loaders to it without restarting Autoware.
Existing routes are cleared. The new map must align with the live Fixposition
`FP_ENU0` origin. The runtime projection loader updates the projection when
switching away from a stale startup map; the vehicle must remain stopped with
Autoware control disabled.
A failed switch blocks route and autonomous commands until a successful retry
or restart. The startup-only map hash service still reports the original map
hash after a hot switch; use the UI runtime-map status for the active map path.
The Fixposition
`FP_ENU0` origin may change after a sensor restart, so verify it against the
map's `map_projector_info.yaml` every time. A generated lanelet/flat pointcloud
map is not a surveyed drivable map and must be validated before vehicle motion.

Prepare SocketCAN according to the actual chassis configuration. Verify emergency
stop, manual takeover and surroundings before enabling hardware. This starts real
hardware drivers:

```bash
./start_scout.bash map_path:=/absolute/path/to/map vehicle_interface_can_interface:=can0
```

Hardware-disabled launch check, with no chassis or sensor drivers:

```bash
./start_scout.bash map_path:=/absolute/path/to/map \
  start_sensor_drivers:=false launch_vehicle_interface:=false rviz:=false
```

The map must contain the Autoware map files and be aligned with Fixposition
`FP_ENU0`. The bridge compensates the device lever arm, but **does not convert
an arbitrary GNSS origin to the map origin**. Verify alignment against surveyed
map coordinates before vehicle operation.

## Interfaces

| Component | Scout configuration |
| --- | --- |
| Vehicle / sensors | `scout_vehicle` / `scout_sensor_kit` |
| Chassis | `scout_base` + `ugv_sdk`, SocketCAN `can0` by default |
| Command adapter | Autoware Control and Gear -> `/scout/cmd_vel` |
| Feedback | `/scout/status` -> Autoware velocity, steering, gear, mode |
| Lidar | RSHELIOS, UDP MSOP 3344 / DIFOP 5566, `/rslidar_points`, frame `rslidar` |
| Fixposition | `tcpcli://192.168.1.103:21000`, `/fixposition/odometry_enu` |
| IMU | Fixposition POI IMU -> `/sensing/imu/imu_data` |

Sensor settings: `src/sensor_component/scout_sensor_kit_launch/config`.
The existing RoboSense driver is retained for Autoware-compatible point fields;
its sensor type and network settings follow ELE Scout. The former CAN INS driver
is disabled. The reusable localization bridge remains in `ins_driver_ez21` and
accepts Fixposition best-effort odometry.

ELE mounting geometry is preserved relative to the chassis. Autoware `base_link`
is at ground level at the rear axle. Wheelbase: 0.498 m; tread: 0.58306 m;
wheel radius: 0.16459 m. Base-to-Fixposition: (0.4495158179, 0, 0.65899) m;
base-to-lidar: (0.4215, 0, 0.78499) m. The combined model owns sensor frames;
driver TF is isolated to avoid multiple parents. Camera and other mesh assets
are visual only, not additional enabled sensor drivers.

Scout is skid-steer, not Ackermann. The adapter uses the equivalent relation
`yaw_rate = velocity * tan(steering_angle) / wheelbase`, limited to 1.0 m/s and
0.8 rad/s by default. Gear is inferred, not physical gearbox feedback. Startup is
manual; autonomous requests require healthy CAN-mode feedback. Missing/stale
ROS commands or status, invalid values and incompatible gear produce zero velocity.
Remote takeover or invalid/stale feedback cancels automatic mode; recovering
feedback alone cannot re-enable motion without another autonomous request.
These checks do not replace chassis firmware timeouts or an independent E-stop.
The bicycle simulator and Smart MPC wheelbase are updated, but slip dynamics and
controller parameters require real Scout calibration before autonomous operation.
The inherited `real_vehicle_minimal` control preset disables optional AEB and
several collision/control checkers. This is a development configuration, not a
road-ready safety configuration; review the preset before any vehicle testing.

## Tests

```bash
source setup_env.bash
export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
python3 -m unittest discover -s src/vehicle/scout_autoware_interface/test -v
python3 -m unittest discover -s tests -v
```

Tests cover command gating/limits, reverse steering, the combined model, sensor
endpoints and best-effort Fixposition localization with lever-arm correction.
Hardware-disabled checks are not real-vehicle acceptance tests.
Live sensor checks confirmed lidar data and Fixposition connectivity, but
Fixposition had no GNSS fix and uninitialized fusion. Its zero-valued outputs
must not be treated as valid localization. The host Ethernet interface also
requires a sensor-network address; the temporary test address was removed.
See [SCOUT_PORTING.md](SCOUT_PORTING.md) for provenance and licensing.

## Scout 定位、高程图与全局可通过性

同一 colcon 工作空间支持启动时选择 Fixposition 或 Autoware Universe 定位，并可同时运行全局高程累积和分块 HT 可通过性识别。RViz 默认显示从全局结果裁出的局部视图，可切换全局概览。

源码、ROS 消息包、模型权重和启动配置均在本仓库；系统 ROS 2、CUDA、CuPy、PyTorch 与官方 ZED SDK 的安装要求见 [Scout 启动与构建说明](SCOUT_LOCALIZATION.md)。地图、录包、SQLite 地图缓存和构建产物不随源码提交。

- [启动、显示与验证](SCOUT_LOCALIZATION.md)
- [高程模块来源与校验](SCOUT_ELEVATION_SOURCES.json)
- [传感器依赖来源](SCOUT_LOCALIZATION_SOURCES.json)
- [可通过性模型来源](src/perception/scout_global_traversability/HT_MODEL_SOURCES.json)
