"""The map from FAST-LIO recordings (publish.map_incremental): one .pcd.

  ros2 run fastlio_manager bag_to_map <bag_dir> [<bag_dir> ...] -o map.pcd
  in the container: docker compose exec fastlio /entrypoint.sh ros2 run fastlio_manager \
                        bag_to_map /maps/fastlio_bags/<folder> -o /maps/map.pcd

Each bag_dir is one FAST-LIO start (fastlio_manager with record_map records one per start). Its
/Laser_map messages are the pieces added since the previous message, in that start's camera_init.
If the recording has a map -> camera_init (a localization such as KISS-Matcher placed FAST-LIO on a
map), the pieces are moved to map with the last one; FAST-LIO's camera_init does not move within a
start. FAST-LIO alone publishes no map frame: then the points stay in camera_init, fine for one
recording, while several would not line up.
A recording cut off by a crash, or one still being written, has no metadata.yaml; it is reindexed
in a temporary folder first (ros2 bag reindex), the recording itself is left as it is.
"""

import argparse
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Transform
from tf2_msgs.msg import TFMessage


def read_session(bag_dir, map_frame, odom_frame):
    """All /Laser_map points of one recording (in odom_frame) and the last map -> odom_frame."""
    if (bag_dir / 'metadata.yaml').exists():
        return read_bag(bag_dir, map_frame, odom_frame)
    # Cut off or still being written: reindex in a temporary folder, so the recording itself is
    # not touched. A file the recorder has just started is still empty (it writes in 1 MB blocks)
    # and reindex fails on it, so only the files with data are linked there.
    print(f'{bag_dir.name}: no metadata.yaml (cut off or still recording), reindexing a copy')
    with tempfile.TemporaryDirectory() as tmp:
        copy = Path(tmp) / bag_dir.name
        copy.mkdir()
        for f in sorted(bag_dir.glob('*.mcap')):
            if f.stat().st_size > 0:
                (copy / f.name).symlink_to(f.resolve())
        subprocess.run(['ros2', 'bag', 'reindex', str(copy), '-s', 'mcap'], check=True,
                       capture_output=True)
        return read_bag(copy, map_frame, odom_frame)


def read_bag(bag_dir, map_frame, odom_frame):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    pieces, transform = [], None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/Laser_map':
            cloud = deserialize_message(data, PointCloud2)
            pieces.append(point_cloud2.read_points_numpy(cloud, field_names=('x', 'y', 'z')))
        elif topic in ('/tf', '/tf_static'):
            for t in deserialize_message(data, TFMessage).transforms:
                if t.header.frame_id == map_frame and t.child_frame_id == odom_frame:
                    transform = t.transform
    points = np.concatenate(pieces) if pieces else np.empty((0, 3), np.float32)
    return points, transform, len(pieces)


def to_map(points, transform):
    """points in camera_init -> map: p_map = R p + t."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return points @ rotation.T + np.array([t.x, t.y, t.z])


def one_per_voxel(points, size):
    """The first point in each size cube, as FAST-LIO's map_voxel_size does."""
    keys = np.floor(points / size).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(first)]


def write_pcd(path, points):
    points = points.astype(np.float32)
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
        f'TYPE F F F\nCOUNT 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(points)}\nDATA binary\n')
    with open(path, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(points.tobytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('bag_dirs', nargs='+', type=Path)
    parser.add_argument('-o', '--output', type=Path, required=True)
    parser.add_argument('--voxel', type=float, default=0.2, help='m, one point per cube (0: off)')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--odom-frame', default='camera_init')
    args = parser.parse_args()

    clouds = []
    for bag_dir in args.bag_dirs:
        try:
            points, transform, messages = read_session(bag_dir, args.map_frame, args.odom_frame)
        except (subprocess.CalledProcessError, RuntimeError) as exc:
            # e.g. a bag still being written that has nothing on disk yet
            print(f'{bag_dir.name}: cannot be read, skipped ({exc})')
            continue
        if transform is None:
            # FAST-LIO alone (its container, no map frame): the points stay in that start's
            # camera_init. Fine for one recording; several would not line up.
            print(f'{bag_dir.name}: no {args.map_frame} -> {args.odom_frame} recorded, '
                  f'its points stay in {args.odom_frame}')
            transform = Transform()  # identity
        t, q = transform.translation, transform.rotation
        print(f'{bag_dir.name}: {messages} messages, {len(points)} points, '
              f'{args.map_frame} -> {args.odom_frame} t=({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) '
              f'q=({q.x:.3f}, {q.y:.3f}, {q.z:.3f}, {q.w:.3f})')
        clouds.append(to_map(points, transform))

    if not clouds:
        raise SystemExit('no readable recording')
    points = np.concatenate(clouds)
    if args.voxel > 0:
        points = one_per_voxel(points, args.voxel)  # pieces of different starts overlap
    write_pcd(args.output, points)
    print(f'{args.output}: {len(points)} points in {args.map_frame}')


if __name__ == '__main__':
    main()
