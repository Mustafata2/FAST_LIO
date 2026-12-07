# FAST-LIO in Docker, started and stopped through ROS services

The container runs `fastlio_manager`. FAST-LIO itself is off until a service starts it.

| Service | Type | What it does |
| --- | --- | --- |
| `/fastlio/start` | `std_srvs/srv/Trigger` | Starts the map recording, then FAST-LIO, and waits for its first `/Odometry` (up to `start_timeout`, 60 s). Does nothing if it is already running. |
| `/fastlio/stop` | `std_srvs/srv/Trigger` | Stops FAST-LIO like Ctrl+C, then the recording. |
| `/fastlio/status` | `std_srvs/srv/Trigger` | Running or not, for how long, when the last odometry came, where it records. |
| `/fastlio/save_map` | `std_srvs/srv/Trigger` | The last recording as one `.pcd`, next to it: `maps/fastlio_bags/<folder>.pcd`. During a run: the map so far, the last seconds may be missing; after `/fastlio/stop`: complete. |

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

`config/` is mounted into the container as `/config`, so no rebuild is needed after an edit:
- `config/fast_lio_livox.yaml` is read by FAST-LIO at each start: stop and start FAST-LIO.
- `config/manager.yaml` is read once, when the container starts: `docker compose restart`.

Map recording on or off for one run, without editing `manager.yaml`:

```bash
RECORD_MAP=false docker compose up -d    # no recording this time
RECORD_MAP=true docker compose up -d     # recording
docker compose up -d                     # as config/manager.yaml says (record_map: true)
```

- `config/manager.yaml`: `fastlio_config` (FAST-LIO's parameter file), `fastlio_args` (more parameters), `use_sim_time` (`true` with a simulator or a bag with `--clock`, `false` on the robot), timeouts.
- `config/fast_lio_livox.yaml`: FAST-LIO for a Livox Mid-360 (`/livox/lidar`, `/livox/imu`) with our memory settings (local map 120 m, `trim_after_delete`, `map_voxel_size`).

`ROS_DOMAIN_ID` comes from the environment (default 0): `ROS_DOMAIN_ID=5 docker compose up -d`. The container uses the host network and IPC, so it is on the same ROS network as the host.

Two DDS settings in `docker-compose.yml`, both tested:
- `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`: the container runs as root, so its DDS shared memory files would belong to root and a host user could not use them; nothing would arrive. UDP works for every user.
- `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, fixed: with `LOCALHOST` the host and the container do not find each other. Keep the host on `SUBNET` too (the default).

## Map recording

FAST-LIO keeps no map in RAM: `config/fast_lio_livox.yaml` has `publish.map_incremental: true`, so each `/Laser_map` message holds only the points added since the last one (one point per 0.2 m cube, x y z), and FAST-LIO drops them once sent. Its memory does not grow with the map, and the map is kept only where `/Laser_map` is recorded.

With `record_map: true` (the default, `config/manager.yaml`) every start records `/Laser_map`, `/tf` and `/tf_static` to `maps/fastlio_bags/<date_time>/`, a new file every minute (`bag_split`), written to disk each time 1 MB has gathered (`bag_cache`). `record_map` only switches the recording.

`maps/` is `docker/maps/` here (set `MAPS_DIR` for another folder). The container runs as root, so the files belong to root: readable as they are, `sudo` to delete them.

- If FAST-LIO stops by itself, the recording is stopped too and closes cleanly (tested with `kill -9`: nothing lost).
- If the whole computer or container goes down, what was still in the 1 MB cache is lost: at 20-60 KB/s, the last 17-55 s.
- FAST-LIO's `/map_save` refuses (it holds no map); the map is the sum of the pieces. `ros2 service call /fastlio/save_map std_srvs/srv/Trigger` adds up the last recording into `maps/fastlio_bags/<folder>.pcd`, one point per 0.2 m cube (after a container restart: the newest recording). For another recording, run `bag_to_map` (in the image) yourself:

  ```bash
  docker compose exec fastlio /entrypoint.sh ros2 run fastlio_manager bag_to_map /maps/fastlio_bags/2026-12-04_15-56-32 -o /maps/map.pcd
  ```

  The folder is the one `/fastlio/stop` names. `docker compose exec` does not run the entrypoint, which sets up ROS: `/entrypoint.sh` in front does.

  It runs once and exits; the map is `docker/maps/map.pcd` on the host. A recording cut off by a crash is reindexed first (in a temporary folder, the recording is left as it is). The points are in that start's `camera_init` (FAST-LIO alone publishes no map frame), so build a map from one recording at a time.

With `record_map: false` nothing records `/Laser_map`, so no map is kept (unless something else records it). To keep the whole map in FAST-LIO's RAM instead, as upstream, set `map_incremental: false` in `config/fast_lio_livox.yaml`; then `/map_save` writes `/maps/fastlio_map.pcd`.

## Contents

- `Dockerfile`: `ros:jazzy`, this repository as `src/FAST_LIO`, `fastlio_manager` and `livox_ros_driver2` (Livox message definitions only) next to it, Release build.
- `fastlio_manager/`: the service node (`manager`) and `bag_to_map`.
- `livox_ros_driver2/`: `CustomMsg` and `CustomPoint`, FAST-LIO's Livox input.
- `entrypoint.sh`: sources ROS and the workspace, then runs the command as PID 1, so `docker stop` reaches `fastlio_manager`.
