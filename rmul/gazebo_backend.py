"""Isolated Fortress backend for sim_rmul_3v3.py. One existing command gate per robot."""
from contextlib import ExitStack
from copy import deepcopy
import json
import math
import os
from pathlib import Path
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

from rmul.rules_2027 import HZ, ZONES, SUPPLY
from rmul.duel_gazebo import ROOT, Monitor, RESOURCES, ros_args, scene, stop_group
from sim_rm_referee import require_isolation


def worker(name, profile, mode='standard'):
    from sim_command_gate import CommandGate
    from sim_wheel_legged_adapter import WheelLeggedAdapter
    require_isolation()
    rclpy.init(args=ros_args(name), signal_handler_options=SignalHandlerOptions.NO)
    executor = SingleThreadedExecutor()
    options = {}
    if mode == 'race':
        import yaml
        from sim_wheel_legged_adapter import default_spec
        if profile != 'F' or name not in ('red_7', 'blue_7'):
            raise ValueError('race limits are restricted to the two wheel-legged sentries')
        spec = yaml.safe_load(default_spec().read_text())
        options['motion_limits'] = (spec['max_vx'], spec['max_omega'], spec['max_ax'], 5.)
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
    """Mount the local CAD base and wheels on the 3V3 velocity proxy."""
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
    for name in ('cad_base', 'wheel_1', 'wheel_2', 'wheel_3', 'wheel_4'):
        link = deepcopy(cad.find(f"link[@name='{name}']"))
        pose = link.findtext('pose').split()
        pose[2] = str(float(pose[2]) + lift)
        link.find('pose').text = ' '.join(pose)
        # No extra contacts or competing drive systems on the planar proxy.
        for collision in link.findall('collision'):
            link.remove(collision)
        model.append(link)
        joint = ET.SubElement(model, 'joint', name=name+'_mount', type='fixed')
        ET.SubElement(joint, 'parent').text = 'chassis'
        ET.SubElement(joint, 'child').text = name


def world(directory, profiles, units):
    scene(directory, profiles, {name: u.pose for name, u in units.items()})
    path = directory/'arena.sdf'
    tree = ET.parse(path)
    arena = tree.find('world')
    cad = ET.parse(RESOURCES/'models/huananhu_demo/model.sdf').find('model')
    for name, u in units.items():
        model = arena.find(f"model[@name='{name}']")
        barrel = model.find(".//visual[@name='barrel_17_42mm']")
        barrel.set('name', 'barrel_17mm')
        barrel.find('geometry/cylinder/radius').text = '.011'
        model.find(".//collision[@name='barrel_envelope']/geometry/cylinder/radius").text = '.011'
        if not u.wheel_legged:
            huananhu_chassis(model, cad, u.slot)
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
    tree.write(path, encoding='utf-8', xml_declaration=True)


class Field(Monitor):
    def __init__(self, profiles):
        super().__init__(profiles)
        self.xy, self.stamps, self.channels = {}, {}, {}
        self.attitude = {}
        self.moving = set()
        self.motion = []
        for name, profile in profiles.items():
            types = dict(auto_cmd_vel=Twist, control_mode=String, gimbal_yaw_position=Float64,
                         gimbal_pitch_position=Float64, referee_state=String)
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
            self.xy[name] = pose
            self.attitude[name] = pitch, roll
            self.stamps[name] = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9

    def fresh_joints(self):
        """Compare simulation timestamps, including when the host runs below real time."""
        return {n: self.joints[n] for n in self.stamps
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
                if arena.race and not halt:
                    joints = self.joints.get(name, {})
                    height = max(.38-joints.get(s+'_leg_joint', 0.) for s in ('left','right'))
                    if lower and height > .21:
                        twist = Twist()
                    self.motion.append((arena.game.tick, name, *u.pose, height, *self.speed.get(name, (0., 0.)),
                                        *self.commands.get(name, (0., 0., 0.)), self.status.get(name)))
                channel['target_height'].publish(Float64(data=.20 if lower else .38))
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


def run(arena, directory, ticks):
    from rmul.arena import record
    units = arena.game.units
    profiles = {n: 'F' if u.wheel_legged else 'B' for n,u in units.items()}
    partition = f'rmul3_{os.getpid()}_{time.time_ns()}'
    os.environ.update(ROS_DOMAIN_ID='219', ROS_LOCALHOST_ONLY='1', ROS_LOG_DIR=str(directory/'ros'),
                      IGN_PARTITION=partition, GZ_PARTITION=partition, IGN_IP='127.0.0.1', GZ_IP='127.0.0.1',
                      IGN_GAZEBO_RESOURCE_PATH=str(RESOURCES/'models'), OPENBLAS_NUM_THREADS='1',
                      IGN_HOMEDIR=str(directory), GZ_HOMEDIR=str(directory))
    require_isolation()
    world(directory, profiles, units)
    from rmul.match import model_check
    inspection = model_check(directory/'arena.sdf')
    (directory/'inspection.json').write_text(json.dumps(inspection, indent=2))
    if any(not (r['initial_within_600'] and r['sdf_within_28kg'] and r['armor_count']==4
                and r['launchers']==1) for r in inspection.values()):
        raise ValueError('check simulator initial model limits in inspection.json')
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'], signal_handler_options=SignalHandlerOptions.NO)
    field = Field(profiles)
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
                start(name, [sys.executable, '-B', str(ROOT / 'scripts/sim_rmul_gazebo.py'), name, profile, mode])
            start('bridge', ['/opt/ros/humble/lib/ros_gz_bridge/parameter_bridge', '--ros-args',
                             '-p', 'config_file:='+str(directory/'bridge.yaml')])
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
                return field.xy.copy(), field.fresh_joints()

            result = record(arena, directory, ticks, measured)
            if arena.race:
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
