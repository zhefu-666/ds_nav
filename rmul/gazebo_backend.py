"""Isolated Fortress backend for sim_rmul_3v3.py. One existing command gate per robot."""
from contextlib import ExitStack
from copy import deepcopy
import json
import yaml
from rmul import folding
from src.simulation_integration.huananhu_sim_resources.scripts.kinematic_math import (
    joint_positions, forward_kinematics, wheel_velocities)
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64, String

from rmul.rules_2027 import HZ, ZONES, SUPPLY, mirror
from rmul.duel_gazebo import ROOT, Monitor, RESOURCES, prefer_nvidia_gpu_env, ros_args, scene, stop_group
from sim_rm_referee import require_isolation


_FASTENER_TOKENS = (
    '螺母', '螺钉', '螺丝', '螺栓', '垫片', '垫圈', '弹垫', '销钉', '卡簧', '螺柱',
    'screw', 'bolt', 'nut', 'washer', 'rivet', 'circlip',
)


def cleanup_stale_gazebo(kill_timeout=1.5):
    """Signal matching local simulator processes via stable Linux PID handles."""
    result = {'terminated': [], 'killed': []}
    skip = {os.getpid(), os.getppid()}
    uid = str(os.getuid())
    pending = {}
    poller = select.poll()
    with ExitStack() as stack:
        for proc in Path('/proc').iterdir():
            if not proc.name.isdecimal() or int(proc.name) in skip:
                continue
            pid = int(proc.name)
            try:
                # Pin the PID before inspecting it so a reused PID cannot be signalled.
                fd = os.pidfd_open(pid)
                try:
                    status = (proc/'status').read_text(errors='replace')
                    if not any(line.startswith('Uid:') and line.split()[1] == uid
                               for line in status.splitlines()):
                        continue
                    args = os.fsdecode((proc/'cmdline').read_bytes()).rstrip('\0').split('\0')
                    # Ruby's ign launcher rewrites argv into a single process title.
                    if Path(args[0]).name.startswith('ruby') and len(args) > 1 and Path(args[1]).name == 'ign':
                        args = args[1:]
                    cmd = ' '.join(args)
                    gazebo = (Path(args[0]).name == 'ign' and args[1:2] == ['gazebo']
                              or args[0].startswith('ign gazebo '))
                    bridge = (args[0].endswith('/ros_gz_bridge/parameter_bridge') or
                              args[0] == 'ros_gz_bridge/parameter_bridge')
                    worker = (Path(args[0]).name == 'sim_rmul_gazebo.py' or
                              (Path(args[0]).name.startswith('python') and
                               next((Path(arg).name for arg in args[1:] if not arg.startswith('-')), '')
                               == 'sim_rmul_gazebo.py'))
                    if not (worker or (gazebo and ('rmul' in cmd or 'arena.sdf' in cmd)) or
                            (bridge and ('rmul' in cmd or 'bridge.yaml' in cmd))):
                        continue
                    signal.pidfd_send_signal(fd, signal.SIGTERM)
                    pending[fd] = pid
                    poller.register(fd, select.POLLIN)
                finally:
                    if fd in pending:
                        stack.callback(os.close, fd)
                    else:
                        os.close(fd)
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue

        deadline = time.monotonic() + kill_timeout
        while pending:
            events = poller.poll(max(0, math.ceil((deadline-time.monotonic())*1000)))
            if not events:
                break
            for fd, _ in events:
                poller.unregister(fd)
                result['terminated'].append(pending.pop(fd))
        for fd, pid in pending.items():
            try:
                signal.pidfd_send_signal(fd, signal.SIGKILL)
                result['killed'].append(pid)
            except ProcessLookupError:
                result['terminated'].append(pid)
            except PermissionError:
                continue
    return result


def worker(name, profile, mode='standard'):
    from sim_command_gate import CommandGate
    from sim_wheel_legged_adapter import WheelLeggedAdapter
    require_isolation()
    rclpy.init(args=ros_args(name), signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    options = {}
    if mode == 'match' and profile == 'B':
        options['motion_limits'] = (1.5, 1.8, 1.5, 5.)
    elif mode in ('race', 'match'):
        import yaml
        from sim_wheel_legged_adapter import default_spec
        if profile != 'F' or name not in ('red_7', 'blue_7'):
            raise ValueError('race limits are restricted to the two wheel-legged sentries')
        spec = yaml.safe_load(default_spec().read_text())
        speed, yaw = spec['max_vx'], spec['max_omega']
        if mode == 'match':
            speed, yaw = min(1.2, speed), min(1.8, yaw)
        options['motion_limits'] = (speed, yaw, spec['max_ax'], 5.)
    gate = CommandGate(**options)
    executor.add_node(gate)
    if profile == 'F':
        executor.add_node(WheelLeggedAdapter(**options))
    else:
        ready = gate.create_publisher(Bool, 'posture_ready', 1)
        gate.create_subscription(JointState, 'joint_states',
                                 lambda msg: ready.publish(Bool(data=bool(msg.name))), qos_profile_sensor_data)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while not stopping:
            executor.spin_once(timeout_sec=.05)
    finally:
        gate.pub.publish(Twist())
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()


def huananhu_chassis(model, cad, slot):
    """Mount full-size CAD on the existing chassis and two gimbal drives."""
    from scipy.spatial.transform import Rotation
    from src.simulation_integration.huananhu_sim_resources.scripts.kinematic_math import (
        forward_kinematics, joint_positions)

    chassis = model.find("link[@name='chassis']")
    for name in ('left_sleeve', 'right_sleeve'):
        chassis.remove(chassis.find(f"visual[@name='{name}']"))
    # Fixed standoffs join the CAD frame to the deck. Roof stripes identify the slot.
    for i, (x, y) in enumerate(((-.12,-.10), (-.12,.10), (.12,-.10), (.12,.10))):
        post = ET.SubElement(chassis, 'visual', name=f'deck_post_{i}')
        ET.SubElement(post, 'pose').text = f'{x} {y} -.1275 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(post, 'geometry'), 'box'), 'size').text = '.02 .02 .185'
        ET.SubElement(ET.SubElement(post, 'material'), 'diffuse').text = '.32 .38 .46 1'
    for i in range(slot):
        stripe = ET.SubElement(chassis, 'visual', name=f'slot_mark_{i}')
        ET.SubElement(stripe, 'pose').text = f'-.095 {(i-(slot-1)/2)*.038} .036 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(stripe, 'geometry'), 'box'), 'size').text = '.075 .018 .002'
    # The upper deck carries the existing gimbal, armor sensors and contact proxy.
    body = chassis.find("collision[@name='body']")
    body.find('geometry/box/size').text = '.32 .26 .07'
    body.find('pose').text = '0 0 0 0 0 0'
    # Align the wheel bottoms with the floor using the CAD wheel envelope.
    wheel = cad.find("link[@name='wheel_1']")
    lift = float(wheel.findtext('collision/geometry/box/size').split()[1])/2 - float(wheel.findtext('pose').split()[2])
    # The captured, folded CAD spans 753 mm. Stand the linkage up as in the
    # source demo and park yaw2 diagonally to fit the 600 mm starting envelope.
    config = json.loads((RESOURCES/'config/model.json').read_text())
    positions = joint_positions(config, math.radians(81), 0., math.radians(37), 0.)
    frames = forward_kinematics(config, positions)
    mounts = {
        'chassis': ('cad_base', 'wheel_1', 'wheel_2', 'wheel_3', 'wheel_4'),
        'gimbal_yaw': ('yaw1', 'yaw1_motor_rotor', 'yaw2', 'yaw2_motor_rotor',
                       'pitch1_crank', 'pitch1_rocker', 'pitch1_coupler',
                       'gas_1_barrel', 'gas_2_barrel'),
        'gimbal_pitch': ('pitch2_head',),
    }
    for parent, pivot in (('gimbal_yaw', 'yaw1'), ('gimbal_pitch', 'pitch2_head')):
        # Keep proxy links and collisions in place, but rotate about the CAD pivots.
        x, y, z = frames[pivot][:3, 3]
        joint = model.find(f"joint[@name='{parent}_joint']")
        yaw = 0.
        if parent == 'gimbal_pitch':
            # Align the proxy's +Y pitch axis with the parked head's hinge.
            axis = cad.findtext("joint[@name='pitch2_joint']/axis/xyz")
            dx, dy, _ = frames[pivot][:3, :3] @ list(map(float, axis.split()))
            yaw = math.atan2(dx, -dy)
        ET.SubElement(joint, 'pose', relative_to='__model__').text = f'{x} {y} {z+lift} 0 0 {yaw}'
        for visual in model.findall(f"link[@name='{parent}']/visual"):
            if visual.find('transparency') is None:
                ET.SubElement(visual, 'transparency').text = '1'
                ET.SubElement(visual, 'cast_shadows').text = 'false'

    for parent, names in mounts.items():
        for name in names:
            link = deepcopy(cad.find(f"link[@name='{name}']"))
            visuals = link.findall('visual')
            fasteners = []
            for visual in visuals:
                filename = Path(visual.findtext('geometry/mesh/uri', '')).name.lower()
                if any(token in filename for token in _FASTENER_TOKENS):
                    fasteners.append(visual)
            if len(fasteners) < len(visuals):
                for visual in fasteners:
                    link.remove(visual)
            frame = frames[name]
            xyz = frame[:3, 3] + [0., 0., lift]
            rpy = Rotation.from_matrix(frame[:3, :3]).as_euler('xyz')
            link.find('pose').text = ' '.join(map(str, (*xyz, *rpy)))
            for collision in link.findall('collision'):
                link.remove(collision)
            if parent != 'chassis':
                # SDF defaults an omitted inertial to 1 kg. Keep the original
                # base/wheel masses and explicitly zero the new fixed links.
                link.find('inertial/mass').text = '0'
                for entry in link.find('inertial/inertia'):
                    entry.text = '0'
            model.append(link)
            joint = ET.SubElement(model, 'joint', name=name+'_mount', type='fixed')
            ET.SubElement(joint, 'parent').text = parent
            ET.SubElement(joint, 'child').text = name


CAD = json.loads((RESOURCES/'config/model.json').read_text())
ZERO = joint_positions(CAD, folding.STAND, 0., folding.PARK, 0.)


def articulated(model, cad, name, entries):
    """Rebase the original CAD joint coordinates to a standing spawn for Fortress."""
    from scipy.spatial.transform import Rotation
    frames = forward_kinematics(CAD, ZERO)
    imu = model.find(".//sensor[@type='imu']")
    contact = model.find(".//sensor[@type='contact']")
    contact.find('contact/collision').text = 'conservative_group_box'
    # Keep the existing referee visual markers and odometry publisher.
    markers = [v for v in model.iter('visual') if v.get('name') in
               ('armor_front', 'armor_back', 'armor_left', 'armor_right', 'barrel_17mm')]
    for child in list(model):
        if child.tag != 'pose' and not child.get('name','').endswith('OdometryPublisher'):
            model.remove(child)
    model.set('canonical_link', 'base_link')
    odom = model.find("plugin[@name='ignition::gazebo::systems::OdometryPublisher']")
    ET.SubElement(odom, 'dimensions').text = '3'
    for item in deepcopy(cad):
        if item.tag == 'link':
            item.find('gravity').text = 'true'
            if item.get('name').startswith('wheel_'):
                # Rollers are represented by low-friction spherical contacts.
                # A rotating cuboid causes periodic vertical kicks.
                for box in item.findall('collision'):
                    item.remove(box)
                wheel = ET.SubElement(item, 'collision', name='roller')
                radius = frames[item.get('name')][2,3]+.062051
                ET.SubElement(ET.SubElement(ET.SubElement(wheel, 'geometry'), 'sphere'), 'radius').text = str(radius)
                ode = ET.SubElement(ET.SubElement(ET.SubElement(wheel, 'surface'), 'friction'), 'ode')
                for key in ('mu','mu2'):
                    ET.SubElement(ode, key).text = '.03'
            frame = frames[item.get('name')]
            xyz = frame[:3,3].copy()
            xyz[2] += .062051
            angles = Rotation.from_matrix(frame[:3,:3]).as_euler('xyz')
            item.find('pose').text = ' '.join(map(str, (*xyz, *angles)))
            if item.get('name') == 'pitch2_head':
                # The stock link-local AABB overhangs the folded CAD by 36 mm.
                # Enclose the same vertices in axes aligned with the tunnel pose.
                import numpy as np
                parked = forward_kinematics(CAD, joint_positions(
                    CAD, 0., 0., 0., folding.PROFILE['aim_rad']))['pitch2_head']
                points = json.loads((RESOURCES/'config/cad_support_vertices.json').read_text())
                rot = parked[:3,:3]
                xyz = np.asarray(points['pitch2_head']) @ rot.T
                center = rot.T @ ((xyz.max(axis=0)+xyz.min(axis=0))/2)
                angles = Rotation.from_matrix(rot.T).as_euler('xyz')
                box = item.find('collision')
                box.find('pose').text = ' '.join(map(str, (*center, *angles)))
                box.find('geometry/box/size').text = ' '.join(map(str, np.ptp(xyz, axis=0)))
            for visual in list(item.findall('visual')):
                if any(t in visual.get('name','') for t in _FASTENER_TOKENS):
                    item.remove(visual)
        elif item.tag == 'joint' and item.get('name') in ZERO:
            for key in ('lower','upper'):
                limit = item.find('axis/limit/'+key)
                limit.text = str(float(limit.text)-ZERO[item.get('name')])
        elif item.tag == 'plugin':
            joint = item.findtext('joint_name')
            if joint:
                topic = f'/{name}/cad_{joint}'
                entries.append(dict(ros_topic_name=topic, gz_topic_name=topic, direction='ROS_TO_GZ',
                                    ros_type_name='std_msgs/msg/Float64', gz_type_name='ignition.msgs.Double'))
            else:
                topic = f'/{name}/' + ('joint_state' if item.get('name').endswith('JointStatePublisher')
                                       else 'actuator_cmd_vel')
            item.find('topic').text = topic
        model.append(item)
    model.find("link[@name='base_link']").append(imu)
    model.find("link[@name='cad_base']").append(contact)
    for marker in markers:
        if marker.get('name') == 'barrel_17mm':
            marker.find('pose').text = '0 0 0 0 0 0'
            ET.SubElement(marker, 'transparency').text = '1'
            model.find("link[@name='pitch2_head']").append(marker)
        else:
            pose = marker.find('pose')
            parts = pose.text.split()
            parts[2] = str(.215-.081-.062051)
            pose.text = ' '.join(parts)
            model.find("link[@name='base_link']").append(marker)


def world(directory, profiles, units):
    scene(directory, profiles, {name: u.pose for name, u in units.items()})
    path = directory/'arena.sdf'
    tree = ET.parse(path)
    arena = tree.find('world')
    if all(u.all_sentry for u in units.values()):
        floor = ET.SubElement(arena, 'model', name='court_floor')
        ET.SubElement(floor, 'static').text = 'true'
        ET.SubElement(floor, 'pose').text = '0 1 .0305 0 0 0'
        surface = ET.SubElement(ET.SubElement(floor, 'link', name='floor'), 'collision', name='carpet')
        ET.SubElement(ET.SubElement(ET.SubElement(surface, 'geometry'), 'box'), 'size').text = '12 8 .1'
        physics = ET.SubElement(arena, 'physics', name='cad', type='ignored')
        ET.SubElement(physics, 'max_step_size').text = '0.004'
        ET.SubElement(physics, 'real_time_factor').text = '1'
    bridge = directory/'bridge.yaml'
    entries = yaml.safe_load(bridge.read_text())
    cad = ET.parse(RESOURCES/'models/huananhu_demo/model.sdf').find('model')
    for name, u in units.items():
        model = arena.find(f"model[@name='{name}']")
        barrel = model.find(".//visual[@name='barrel_17_42mm']")
        barrel.set('name', 'barrel_17mm')
        barrel.find('geometry/cylinder/radius').text = '.011'
        model.find(".//collision[@name='barrel_envelope']/geometry/cylinder/radius").text = '.011'
        if u.all_sentry:
            articulated(model, cad, name, entries)
        elif profiles.get(name) != 'F':
            huananhu_chassis(model, cad, u.slot)
    bridge.write_text(yaml.safe_dump(entries))
    for name, (x,y,w,h) in {**ZONES, **SUPPLY}.items():
        tile = ET.SubElement(arena, 'model', name='card_'+name)
        ET.SubElement(tile, 'static').text = 'true'
        z = .284 if name in ('R','B') else .092 if name == 'mid' else .085
        ET.SubElement(tile, 'pose').text = f'{x} {y} {z} 0 0 0'
        surface = ET.SubElement(ET.SubElement(tile, 'link', name='mark'), 'visual', name='zone')
        box = ET.SubElement(ET.SubElement(surface, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = f'{w} {h} .001'
        color = {'red':'.65 .08 .05 1', 'blue':'.06 .25 .72 1'}.get(name, '.06 .52 .25 1')
        ET.SubElement(ET.SubElement(surface, 'material'), 'diffuse').text = color
    # Inline the field so its mesh also resolves without GUI resource paths.
    models = RESOURCES/'models'
    field = arena.find("model[@name='rmul_2027']")
    include = field.find('include')
    if include is not None and include.findtext('uri') == 'model://rmul_2027':
        field.remove(include)
        field.append(ET.parse(models/'rmul_2027/model.sdf').find('model'))
    import hashlib
    ascii_dir = path.parent / 'meshes_ascii'
    for uri in arena.iter('uri'):
        value = (uri.text or '').strip()
        target = None
        if value.startswith('model://'):
            cand = (models/value.removeprefix('model://')).resolve()
            if cand.is_relative_to(models) and cand.is_file():
                target = cand
        elif value.startswith('file://'):
            cand = Path(value.removeprefix('file://'))
            if cand.is_file():
                target = cand
        if target is not None:
            text_path = str(target)
            # Gazebo Ogre2/SystemPaths fails to resolve non-ASCII UTF-8 filenames; use ASCII symlinks.
            if not text_path.isascii() or target.suffix == '.STL':
                ascii_dir.mkdir(parents=True, exist_ok=True)
                digest = hashlib.sha256(text_path.encode('utf-8')).hexdigest()[:16]
                link = ascii_dir / f'mesh_{digest}{target.suffix.lower()}'
                if not link.exists() and not link.is_symlink():
                    link.symlink_to(target)
                text_path = str(link)
            uri.text = 'file://' + text_path
    tree.write(path, encoding='utf-8', xml_declaration=True)


class Field(Monitor):
    def __init__(self, profiles, folding_names=()):
        super().__init__(profiles)
        self.wheels = {n: {} for n in folding_names}
        self.xy, self.stamps, self.channels = {}, {}, {}
        self.attitude = {}
        self.elevation = {}
        self.moving = set()
        self.motion = []
        for name, profile in profiles.items():
            types = dict(auto_cmd_vel=Twist, control_mode=String, gimbal_yaw_position=Float64,
                         gimbal_pitch_position=Float64, referee_state=String)
            if name in self.wheels:
                types.update({'cad_'+key: Float64 for key in ZERO})
            if profile == 'F':
                types['target_height'] = Float64
            self.channels[name] = {key: self.create_publisher(kind, f'/{name}/{key}', 10)
                                   for key, kind in types.items()}

    def truth(self, name, msg):
        super().truth(name, msg)
        if self.enabled:
            p, q = msg.pose.pose.position, getattr(msg.pose.pose, 'orientation', None)
            yaw = pitch = roll = 0.0
            if q is not None:
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                pitch = math.asin(max(-1., min(1., 2*(q.w*q.y-q.z*q.x))))
                roll = math.atan2(2*(q.w*q.x+q.y*q.z), 1-2*(q.x*q.x+q.y*q.y))
            pose = p.x, p.y, yaw
            if not all(map(math.isfinite, (*pose, pitch, roll))):
                raise ValueError('invalid truth')
            self.elevation[name] = p.z
            self.xy[name] = pose
            self.attitude[name] = pitch, roll
            self.stamps[name] = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9

    def fresh_joints(self):
        """Compare simulation timestamps, including when the host runs below real time."""
        return {n: ({k: v+ZERO.get(k, 0.) for k,v in self.joints[n].items()}
                    if n in getattr(self, 'wheels', {}) else self.joints[n]) for n in self.stamps
                if n in self.joint_stamps and abs(self.stamps[n]-self.joint_stamps[n]) <= .10}

    def send(self, arena, halt=False):
        for name, channel in self.channels.items():
            u = arena.game.units[name]
            active = not halt and u.active_robot and arena.game.tick >= u.chassis_until
            twist = Twist()
            if active:
                twist.linear.x, twist.linear.y, twist.angular.z = arena.velocity[name]
            channel['control_mode'].publish(String(data='auto' if active else 'disabled'))
            if 'target_height' in channel:
                lower = arena.lower(u)
                if (arena.race or arena.match_speed) and not halt:
                    joints = self.joints.get(name, {})
                    height = max(.38-joints.get(s+'_leg_joint', 0.) for s in ('left','right'))
                    if lower and (height >= .21 if arena.match_speed else height > .21):
                        twist = Twist()
                    self.motion.append((arena.game.tick, name, *u.pose, height, *self.speed.get(name, (0., 0.)),
                                        *self.commands.get(name, (0., 0., 0.)), self.status.get(name)))
                channel['target_height'].publish(Float64(data=.20 if lower else .38))
            if u.all_sentry:
                if not u.posture_ready:
                    twist = Twist()
                wheels = self.wheels[name]
                for key, rate in wheel_velocities(CAD, twist.linear.x, twist.linear.y, twist.angular.z).items():
                    wheels[key] = wheels.get(key, 0.) + rate/HZ
                yaw, pitch = arena.aim[name]
                q = joint_positions(CAD, u.fold_request, yaw, folding.PARK*u.fold_request/folding.STAND,
                                    pitch, wheels)
                for key, value in q.items():
                    channel['cad_'+key].publish(Float64(data=float(value-ZERO[key])))
                # Fortress differentiates against the origin on its first sample.
                # There is no measured velocity interval at tick zero.
                if arena.game.tick and not halt:
                    self.motion.append((arena.game.tick, name, *u.pose, folding.height(u),
                                        *self.speed.get(name, (0.,0.)),
                                        *self.commands.get(name, (0.,0.,0.)), self.status.get(name)))
            channel['auto_cmd_vel'].publish(twist)
            if not u.active_robot:
                channel['referee_state'].publish(String(data=json.dumps(
                    dict(alive=False, hp=u.hp, ammo=u.ammo, heat=u.heat, weak=u.weak))))
                continue
            yaw, pitch = arena.aim[name]
            channel['gimbal_yaw_position'].publish(Float64(data=yaw))
            channel['gimbal_pitch_position'].publish(Float64(data=-pitch))
            channel['referee_state'].publish(String(data=json.dumps(
                dict(alive=bool(u.hp), hp=u.hp, ammo=u.ammo, heat=u.heat, weak=u.weak))))
            if self.status.get(name) == 'active' and self.speed.get(name, (0.,))[0] > .02:
                self.moving.add(name)


def inspect_world(directory):
    from rmul.match import model_check
    inspection = model_check(directory/'arena.sdf')
    (directory/'inspection.json').write_text(json.dumps(inspection, indent=2))
    if any(not (r['initial_within_600'] and r['sdf_within_28kg'] and r['armor_count']==4
                and r['launchers']==1) for r in inspection.values()):
        raise ValueError('check simulator initial model limits in inspection.json')


def _configure_routes(arena, profiles):
    # The fixed-height huananhu_demo cannot crouch under the tunnel roof.
    for name, u in arena.game.units.items():
        if not u.all_sentry and u.slot == 7 and profiles[name] != 'F':
            arena.paths[name] = [mirror(p, u.team) for p in
                                 ((-4.0, -1.75), (-.72, -1.75), (-.72, 1.8))]


def run(arena, directory, ticks, *, cleanup=True):
    from rmul.arena import record
    units = arena.game.units
    profiles = {n: 'B' for n in units}
    _configure_routes(arena, profiles)
    partition = f'rmul3_{os.getpid()}_{time.time_ns()}'
    os.environ.update(ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(directory/'ros'),
                      IGN_PARTITION=partition, GZ_PARTITION=partition, IGN_IP='127.0.0.1', GZ_IP='127.0.0.1',
                      IGN_GAZEBO_RESOURCE_PATH=str(RESOURCES/'models'), OPENBLAS_NUM_THREADS='1',
                      IGN_HOMEDIR=str(directory), GZ_HOMEDIR=str(directory))
    require_isolation()
    world(directory, profiles, units)
    inspect_world(directory)
    (directory/'cleanup.json').write_text(json.dumps(cleanup_stale_gazebo() if cleanup else {"skipped": True}))
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'], signal_handler_options=SignalHandlerOptions.NO)
    field = Field(profiles, [n for n,u in units.items() if u.all_sentry])
    children = {}
    with ExitStack() as stack:
        def interrupt(*_):
            raise KeyboardInterrupt

        stack.callback(signal.signal, signal.SIGTERM, signal.signal(signal.SIGTERM, interrupt))

        def start(key, args):
            log = stack.enter_context((directory/(key+'.log')).open('x'))
            children[key] = subprocess.Popen(args, start_new_session=True, stdout=log, stderr=subprocess.STDOUT,
                env=dict(os.environ, HOME=str(directory)) if key == 'gazebo' else None)

        def wait(condition, seconds):
            deadline = time.monotonic()+seconds
            while not condition():
                rclpy.spin_once(field, timeout_sec=.05)
                if any(p.poll() is not None for p in children.values()):
                    raise RuntimeError('simulator process stopped')
                if time.monotonic() > deadline:
                    raise TimeoutError(f'simulation stalled {field.stamps} {field.status}')

        try:
            until = time.monotonic()+1.
            wait(lambda: time.monotonic() > until, 3)
            graph = field.graph(profiles)
            for name, channels in field.channels.items():
                for key, pub in channels.items():
                    graph[pub.topic_name] = [i.node_name for i in field.get_publishers_info_by_topic(pub.topic_name)
                                             if i.node_name != field.get_name()]
            if any(owner != '/arena_observer' for nodes in graph.values() for owner in nodes):
                raise RuntimeError('simulation domain occupied')
            field.enabled = True
            for name, profile in profiles.items():
                mode = 'race' if arena.race and profile == 'F' else 'standard'
                if arena.match_speed:
                    mode = 'match'
                start(name, [sys.executable, '-B', str(ROOT / 'scripts/sim_rmul_gazebo.py'), name, profile, mode])
            start('bridge', ['/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge', '--ros-args',
                             '-p', 'config_file:='+str(directory/'bridge.yaml')])
            prefer_nvidia_gpu_env()
            start('gazebo', ['ign', 'gazebo', '-r', '-s', str(directory/'arena.sdf')])
            wait(lambda: all(n in field.xy and n in field.joints and n in field.status for n in units), 30)
            if any(math.dist(field.xy[n][:2], u.pose[:2]) > .06 for n,u in units.items()):
                raise RuntimeError('incorrect spawn')
            start_time = max(field.stamps.values())

            def measured():
                field.send(arena)
                target = start_time + (arena.game.tick+1)/HZ
                wait(lambda: min(field.stamps.values()) >= target, 5)
                if max(field.stamps.values())-target > .3:
                    raise RuntimeError('truth stream out of sync')
                for name, u in units.items():
                    u.pitch_rad, u.roll_rad = field.attitude[name]
                    if u.all_sentry:
                        u.base_z = field.elevation[name]
                return field.xy.copy(), field.fresh_joints()

            result = record(arena, directory, ticks, measured)
            if arena.race or arena.match_speed:
                import csv
                with (directory/'motion.csv').open('x', newline='') as stream:
                    writer = csv.writer(stream)
                    writer.writerow('tick robot x y yaw height speed yaw_rate vx vy omega gate'.split())
                    writer.writerows(field.motion)
            publishers = {topic: owners for topic, owners in field.graph(profiles).items() if owners}
            result.update(contacts=field.contacts, moving=sorted(field.moving), partition=partition,
                          profiles=profiles, publishers=publishers)
            if not all(len(nodes) == 1 for nodes in publishers.values()):
                raise RuntimeError('publisher conflict')
        finally:
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            field.send(arena, halt=True)
            exited = {k: stop_group(p) for k,p in reversed(list(children.items()))}
            codes = {k: p.poll() for k,p in children.items()}
            (directory/'shutdown.json').write_text(json.dumps(dict(exited=exited, exit_codes=codes)))
            field.destroy_node()
            rclpy.try_shutdown()
    if not all(exited.values()) or any(codes.values()):
        raise RuntimeError('unclean shutdown')
    return result


if __name__ == '__main__':
    worker(*sys.argv[1:])
