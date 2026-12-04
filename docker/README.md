# FAST-LIO in Docker, started and stopped through ROS services

The container runs `fastlio_manager`. FAST-LIO itself is off until a service starts it.

| Service | Type | What it does |
| --- | --- | --- |
| `/fastlio/start` | `std_srvs/srv/Trigger` | Starts FAST-LIO and waits for its first `/Odometry` (up to `start_timeout`, 60 s). Does nothing if it is already running. |
| `/fastlio/stop` | `std_srvs/srv/Trigger` | Stops FAST-LIO like Ctrl+C. |
| `/fastlio/status` | `std_srvs/srv/Trigger` | Running or not, for how long, and when the last odometry came. |

Every start is a new FAST-LIO process: it starts over in its own `camera_init` frame. It publishes `camera_init -> body`, `/Odometry` and its clouds; nothing else (no `map` frame).

## Build and run

Clone with `--recursive` (FAST-LIO's ikd-Tree is a submodule):

```bash
git clone --recursive -b subt https://github.com/Mustafata2/FAST_LIO.git
cd FAST_LIO/docker
docker compose build
docker compose up -d
```

From the host, or any machine on the same ROS network:

```bash
ros2 service call /fastlio/start std_srvs/srv/Trigger
ros2 service call /fastlio/status std_srvs/srv/Trigger
ros2 service call /fastlio/stop std_srvs/srv/Trigger
```

`docker compose down` also stops FAST-LIO cleanly if it is running.

## Settings

`config/` is mounted into the container as `/config`: edit it and restart FAST-LIO (stop, start), no rebuild needed.

- `config/manager.yaml`: `fastlio_config` (FAST-LIO's parameter file), `fastlio_args` (more parameters), `use_sim_time` (`true` with a simulator or a bag with `--clock`, `false` on the robot), timeouts.
- `config/fast_lio_livox.yaml`: FAST-LIO for a Livox Mid-360 (`/livox/lidar`, `/livox/imu`) with our memory settings (local map 120 m, `trim_after_delete`, `map_voxel_size`).

`ROS_DOMAIN_ID` comes from the environment (default 0): `ROS_DOMAIN_ID=5 docker compose up -d`. The container uses the host network and IPC, so it is on the same ROS network as the host.

Two DDS settings in `docker-compose.yml`, both tested:
- `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`: the container runs as root, so its DDS shared memory files would belong to root and a host user could not use them; nothing would arrive. UDP works for every user.
- `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, fixed: with `LOCALHOST` the host and the container do not find each other. Keep the host on `SUBNET` too (the default).

FAST-LIO's `/map_save` writes `/maps/fastlio_map.pcd`, which is `docker/maps/` here (set `MAPS_DIR` for another folder).

## Contents

- `Dockerfile`: `ros:jazzy`, this repository as `src/FAST_LIO`, `fastlio_manager` and `livox_ros_driver2` (Livox message definitions only) next to it, Release build.
- `fastlio_manager/`: the service node.
- `livox_ros_driver2/`: `CustomMsg` and `CustomPoint`, FAST-LIO's Livox input.
- `entrypoint.sh`: sources ROS and the workspace, then runs the command as PID 1, so `docker stop` reaches `fastlio_manager`.
