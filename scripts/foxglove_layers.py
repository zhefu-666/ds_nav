"""Display-only ROS 2 layers. Run via foxglove_layers.bash on the mapping host."""
from array import array
import os
import subprocess
import time

import numpy as np
import rclpy
from tf2_ros import Buffer, TransformListener, TransformException
from std_msgs.msg import ColorRGBA
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from visualization_msgs.msg import Marker


def classify(xyz):
    # Estimate a local floor from neighboring cell minima. No navigation semantics.
    cells = np.floor(xyz[:, :2] / .25).astype(int)
    groups = {}
    for cell, z in zip(cells, xyz[:, 2]):
        groups.setdefault(tuple(cell), []).append(z)
    lows = {k: min(v) for k, v in groups.items() if len(v) >= 3}
    floors = {}
    for (x, y), zs in groups.items():
        nearby = sorted(lows[x+i, y+j] for i in (-1, 0, 1) for j in (-1, 0, 1)
                        if (x+i, y+j) in lows)
        if len(zs) < 3 or len(nearby) < 3:
            continue
        floor = nearby[len(nearby)//4]
        if abs(floor) <= .35:
            floors[x, y] = floor
    rows = []
    for pt, cell in zip(xyz, cells):
        floor = floors.get(tuple(cell))
        if floor is None:
            continue
        h = abs(pt[2] - floor)
        if h < 1.5 and abs(pt[2]) < 1.8:
            rows.append((*pt, 0 if h < .08 else 1 if h < .20 else 2))
    return np.asarray(rows).reshape(-1, 4)


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def terrain_grid(rows, grid, tf):
    info = grid.info
    origin = info.origin.position
    t = tf.translation
    world = rows[:, :3] @ rotation(tf.rotation).T + [t.x-origin.x, t.y-origin.y, t.z-origin.z]
    local = world @ rotation(info.origin.orientation)
    indices = np.floor(local[:, :2] / info.resolution).astype(int)
    # Keep the largest observed height class per known cell, without modifying /map.
    levels = {}
    for (x, y), level in zip(indices, rows[:, 3]):
        if 0 <= x < info.width and 0 <= y < info.height and grid.data[y*info.width+x] >= 0:
            levels[x, y] = max(levels.get((x, y), 0), int(level))
    layer = Marker(header=grid.header, ns='terrain', type=Marker.CUBE_LIST)
    layer.pose = info.origin
    layer.scale.x = layer.scale.y = info.resolution
    layer.scale.z = .002
    layer.color.a = .68
    palette = [ColorRGBA(r=r, g=g, b=b, a=.68) for r, g, b in
               [(.20, .83, .60), (1., .69, .12), (1., .25, .36)]]
    for (x, y), level in levels.items():
        layer.points.append(Point(x=float((x+.5)*info.resolution),
                                  y=float((y+.5)*info.resolution), z=.004))
        layer.colors.append(palette[level])
    if not levels:
        layer.action = Marker.DELETE
    return layer


def cloud(header, points):
    fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
              for i, name in enumerate(('x', 'y', 'z'))]
    return PointCloud2(header=header, height=1, width=len(points), fields=fields,
                       point_step=12, row_step=points.nbytes,
                       data=array('B', points.tobytes()), is_dense=True)


def main():
    parent = os.getppid()
    rclpy.init()
    node = rclpy.create_node('liu_display_layers')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    pubs = {key: node.create_publisher(kind, '/liu_view/'+key, 1)
            for key, kind in [('map3d', PointCloud2), ('terrain', Marker),
                              ('history', Marker), ('shadow', Marker)]}

    buffer = Buffer()
    listener = TransformListener(buffer, node)
    grid = None

    def grid_cb(msg):
        nonlocal grid
        grid = msg

    node.create_subscription(OccupancyGrid, '/map', grid_cb, qos)

    def map_cb(m):
        if not m.width or m.is_bigendian or [f.offset for f in m.fields[:3]] != [0,4,8]:
            return
        xyz = np.ndarray((m.height, m.width, 3), '<f4', buffer=m.data,
                         strides=(m.row_step, m.point_step, 4)).reshape(-1, 3)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        # One return per 8 cm voxel, bounded transfer even on larger maps.
        _, idx = np.unique(np.floor(xyz/.08), axis=0, return_index=True)
        xyz = xyz[idx[::max(1, (len(idx)+39999)//40000)]]
        pubs['map3d'].publish(cloud(m.header, xyz))
        if grid is None or grid.info.resolution <= 0:
            return
        try:
            tf = buffer.lookup_transform(grid.header.frame_id, m.header.frame_id,
                                         rclpy.time.Time()).transform
        except TransformException:
            pubs['terrain'].publish(Marker(ns='terrain', action=Marker.DELETE))
            return
        pubs['terrain'].publish(terrain_grid(classify(xyz), grid, tf))

    def path_cb(m):
        if not m.poses:
            return
        line = Marker(header=m.poses[-1].header, ns='history', type=Marker.LINE_STRIP)
        line.pose.orientation.w = 1.
        line.scale.x = .055
        line.color.r, line.color.g, line.color.b, line.color.a = .04, .55, 1., 1.
        last = None
        for pose in m.poses:
            p = pose.pose.position
            if last is None or (p.x-last.x)**2+(p.y-last.y)**2 >= .04**2:
                line.points.append(Point(x=p.x, y=p.y, z=.045))
                last = p
        if len(line.points) == 1:
            line.points.append(line.points[0])
        pubs['history'].publish(line)

    last_shadow = 0.

    def shadow_cb(m):
        nonlocal last_shadow
        if time.monotonic()-last_shadow < .1:
            return
        last_shadow = time.monotonic()
        disk = Marker(header=m.header, ns='shadow', type=Marker.CYLINDER)
        disk.pose.position.x, disk.pose.position.y = m.pose.pose.position.x, m.pose.pose.position.y
        disk.pose.position.z = .015
        disk.pose.orientation.w = 1.
        disk.scale.x = disk.scale.y = .44
        disk.scale.z = .012
        disk.color.a = .8
        pubs['shadow'].publish(disk)

    node.create_subscription(Odometry, '/aft_mapped_to_init', shadow_cb, qos)
    # Take periodic snapshots instead of decoding every multi-MB ROS message.
    active = {}
    def sample(kind, topic, callback):
        if topic in active:
            return
        def once(msg):
            node.destroy_subscription(active.pop(topic))
            callback(msg)
        active[topic] = node.create_subscription(kind, topic, once, qos)

    node.create_timer(5., lambda: sample(PointCloud2, '/Laser_map', map_cb))
    node.create_timer(4., lambda: sample(Path, '/path', path_cb))
    bridge = subprocess.Popen([
        '/opt/ros/humble/lib/foxglove_bridge/foxglove_bridge', '--ros-args',
        '-r', '__node:=liu_view_bridge', '-p', 'address:=127.0.0.1', '-p', 'port:=8766',
        '-p', 'capabilities:=[connectionGraph]', '-p', 'max_qos_depth:=1',
        '-p', 'num_threads:=2', '-p', 'sysinfo:=false',
        '-p', 'topic_whitelist:=["^/(map|tf|tf_static|liu_view/(map3d|terrain|history|shadow))$"]'])
    try:
        while rclpy.ok() and bridge.poll() is None and os.getppid() == parent:
            rclpy.spin_once(node, timeout_sec=.5)
    finally:
        bridge.terminate()
        bridge.wait(timeout=5)
        node.destroy_node()


if __name__ == '__main__':
    main()
