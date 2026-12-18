"""ROS 2 mock hardware and perception. No in-process replacements of server APIs."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from std_msgs.msg import String, Float32
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, Trigger
from xbot_msgs.msg import (
    JointState, JointCommand, JointDeviceInfo, Statistics2, TaskStatistics,
    ThreadStatistics, CustomState,
)
from xbot_msgs.srv import (
    GetPluginList, GetParameterInfo, SetString, SetControlMask, SetBoolList,
)

from settings import NUM_JOINTS

PLUGINS = ['homing', 'ros_control', 'impedance']


def robot_description(joint_names):
    links = ['<link name="base_link"><visual><geometry><box size="0.3 0.3 0.1"/></geometry></visual></link>']
    for i, name in enumerate(joint_names):
        parent = 'base_link' if i == 0 else f'link_{i}'
        links.append(f'''<link name="link_{i+1}"><visual><origin xyz="0 0 0.12"/>
          <geometry><cylinder radius="0.04" length="0.24"/></geometry>
          <material name="mock_blue"><color rgba="0.15 0.5 0.9 1"/></material></visual></link>
          <joint name="{name}" type="revolute"><parent link="{parent}"/>
          <child link="link_{i+1}"/><origin xyz="0 0 0.24"/><axis xyz="0 1 0"/>
          <limit lower="-2.5" upper="2.5" effort="60" velocity="2"/></joint>''')
    return '<robot name="xbot2_mock_arm">' + ''.join(links) + '</robot>'


class MockRobot(Node):
    def __init__(self, sensors=False):
        super().__init__('mock_perception' if sensors else 'mock_xbotcore')
        self.sensors = sensors
        self.started = time.monotonic()
        self.fault = False
        self.tick_count = 0
        self.diag = self.create_publisher(DiagnosticArray, '/diagnostics_agg', 10)
        # raw diagnostics, as XBot2 publishes them: per joint fault state
        self.raw_diag = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.fault_life = {'occurrences': 0, 'detected_at': 0.0, 'cleared_at': 0.0}
        self.fault_published = None
        self.ready = Path('/home/mock/runtime/sensors.ready' if sensors else '/home/mock/runtime/robot.ready')
        self.create_service(SetBool, '/mock/perception_fault' if sensors else '/mock/inject_fault', self.inject_fault)
        if not sensors:
            self.joint_names = [f'joint_{i + 1}' for i in range(NUM_JOINTS)]
            self.positions = [0.0] * NUM_JOINTS
            self.references = [None] * NUM_JOINTS
            self.stiffness = [50.0] * NUM_JOINTS
            self.damping = [5.0] * NUM_JOINTS
            self.effort = [0.0] * NUM_JOINTS
            self.motors = [True] * NUM_JOINTS
            self.brakes = [False] * NUM_JOINTS
            self.mask = 255
            self.filter_active = True
            self.cutoff = 10.0
            self.plugins = {p: 'Running' if p == 'ros_control' else 'Stopped' for p in PLUGINS}
            self.params = {'mock/amplitude': 0.25, 'mock/frequency': 0.15}
            self.js_pub = self.create_publisher(JointState, '/xbotcore/joint_states', 10)
            self.stats_pub = self.create_publisher(Statistics2, '/xbotcore/statistics', 10)
            self.jdev_pub = self.create_publisher(JointDeviceInfo, '/xbotcore/joint_device_info', 10)
            self.vbatt_pub = self.create_publisher(Float32, '/xbotcore/vbatt', 10)
            self.iload_pub = self.create_publisher(Float32, '/xbotcore/iload', 10)
            self.temp_pubs = [self.create_publisher(CustomState, '/xbotcore/temperature_' + t, 10) for t in ('motor', 'driver')]
            self.urdf_pub = self.create_publisher(String, '/xbotcore/robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.urdf_pub.publish(String(data=robot_description(self.joint_names)))
            self.create_subscription(JointCommand, '/xbotcore/command', self.command, 10)
            self.create_subscription(Twist, '/mock/cmd_vel', self.cmd_vel, 10)
            self.last_cmd_vel = None
            self.create_service(GetPluginList, '/xbotcore/get_plugin_list', self.plugin_list)
            for p in PLUGINS:
                self.create_service(SetBool, f'/xbotcore/{p}/switch', lambda req, res, p=p: self.switch(p, req, res))
                self.create_service(Trigger, f'/xbotcore/{p}/abort', lambda req, res, p=p: self.abort(p, res))
            self.create_service(GetParameterInfo, '/xbotcore/get_parameter_info', self.parameter_info)
            self.create_service(SetString, '/xbotcore/set_parameter_values', self.set_parameters)
            self.create_service(SetControlMask, '/xbotcore/joint_master/set_control_mask', self.set_mask)
            self.create_service(SetBool, '/xbotcore/enable_joint_filter', self.set_filter)
            for profile in ('default', 'smooth', 'fast'):
                self.create_service(Trigger, '/xbotcore/set_filter_profile_' + profile,
                                    lambda req, res, p=profile: self.set_profile(p, res))
            self.create_service(SetBoolList, '/xbotcore/motor_ctrl', lambda req, res: self.set_joint_flags(self.motors, req, res))
            self.create_service(SetBoolList, '/xbotcore/brake_ctrl', lambda req, res: self.set_joint_flags(self.brakes, req, res))
            self.create_timer(1.0 / 50, self.telemetry)
        self.create_timer(1.0, self.diagnostics)
        print(f'MOCK {self.get_name()} ready', flush=True)

    @staticmethod
    def ok(res, message='mock command applied'):
        res.success, res.message = True, message
        return res

    def inject_fault(self, req, res):
        now = time.time()
        if req.data and not self.fault:
            self.fault_life.update(occurrences=self.fault_life['occurrences'] + 1, detected_at=now, cleared_at=0.0)
        elif self.fault and not req.data:
            self.fault_life['cleared_at'] = now
        self.fault = req.data
        print(f'MOCK injected fault={self.fault}', flush=True)
        return self.ok(res)

    def plugin_list(self, req, res):
        res.plugins = PLUGINS
        return res

    def switch(self, plugin, req, res):
        if self.fault and req.data:
            res.success, res.message = False, 'mock fault active'
            return res
        self.plugins[plugin] = 'Running' if req.data else 'Stopped'
        return self.ok(res)

    def abort(self, plugin, res):
        self.plugins[plugin] = 'Aborted'
        return self.ok(res)

    def parameter_info(self, req, res):
        names = req.name or list(self.params)
        res.name = names
        res.ok = [n in self.params for n in names]
        res.value = [json.dumps(self.params.get(n)) for n in names]
        res.type = ['double'] * len(names)
        res.descriptor = [json.dumps({'description': 'Mock animation parameter', 'min': 0.0,
                                     'max': 1.0 if n.endswith('frequency') else 2.0}) for n in names]
        return res

    def set_parameters(self, req, res):
        try:
            values = json.loads(req.request)
            if not isinstance(values, dict) or not values:
                raise ValueError('expected a JSON object of parameter names and numbers')
            for n, v in values.items():
                limit = 1.0 if n.endswith('frequency') else 2.0
                if n not in self.params or isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v <= limit:
                    raise ValueError(f'invalid parameter {n}')
            self.params.update(values)
            return self.ok(res)
        except (ValueError, TypeError) as exc:
            res.success, res.message = False, str(exc)
            return res

    def set_mask(self, req, res):
        self.mask = req.ctrl_mask
        return self.ok(res)

    def set_filter(self, req, res):
        self.filter_active = req.data
        return self.ok(res)

    def set_profile(self, profile, res):
        self.cutoff = {'default': 10.0, 'smooth': 3.0, 'fast': 30.0}[profile]
        return self.ok(res)

    def set_joint_flags(self, flags, req, res):
        if len(req.name) != len(req.request) or any(n not in self.joint_names for n in req.name):
            res.success, res.message = False, 'invalid joint names or array lengths'
            return res
        for n, v in zip(req.name, req.request):
            flags[self.joint_names.index(n)] = v
        return self.ok(res)

    def cmd_vel(self, msg):
        # cartesian velocity reference from the GUI (Joy tab); only recorded
        self.last_cmd_vel = msg

    def command(self, msg):
        if self.fault or self.mask == 0:
            return
        for j, name in enumerate(msg.name):
            if name not in self.joint_names or j >= len(msg.ctrl_mode):
                continue
            i, mode = self.joint_names.index(name), msg.ctrl_mode[j]
            if not self.motors[i] or self.brakes[i]:
                continue
            for flag, field, target in ((1, 'position', self.references), (8, 'stiffness', self.stiffness),
                                        (16, 'damping', self.damping), (4, 'effort', self.effort)):
                data = getattr(msg, field)
                if mode & flag and j < len(data) and math.isfinite(data[j]):
                    target[i] = max(-2.5, min(2.5, data[j])) if flag == 1 else data[j]
            if mode & 2 and j < len(msg.velocity):
                self.references[i] = max(-2.5, min(2.5, self.positions[i] + msg.velocity[j] * 0.02))

    def telemetry(self):
        elapsed = time.monotonic() - self.started
        previous = self.positions[:]
        for i in range(NUM_JOINTS):
            if not self.fault and self.mask and self.motors[i] and not self.brakes[i]:
                target = self.references[i]
                if target is None:
                    target = self.params['mock/amplitude'] * math.sin(elapsed * 2 * math.pi * self.params['mock/frequency'] + i * 0.5)
                self.positions[i] += max(-0.04, min(0.04, target - self.positions[i]))
        velocities = [(q - p) * 50 for q, p in zip(self.positions, previous)]
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.link_position = msg.motor_position = self.positions
        msg.link_velocity = msg.motor_velocity = velocities
        msg.position_reference = [self.positions[i] if q is None else q for i, q in enumerate(self.references)]
        msg.velocity_reference = velocities
        msg.effort = msg.motor_effort = msg.effort_reference = self.effort
        msg.stiffness, msg.damping = self.stiffness, self.damping
        msg.temperature_motor = [35.0 + 2 * math.sin(elapsed * 0.05 + i) for i in range(NUM_JOINTS)]
        msg.temperature_driver = [30.0] * NUM_JOINTS
        msg.motor_status = [int(v) for v in self.motors]
        msg.brake_status = [int(v) for v in self.brakes]
        self.js_pub.publish(msg)
        if self.tick_count % 5 == 0:
            thread = ThreadStatistics(name='main', expected_period=0.002, period=0.002, total_time=0.0004, state='Running')
            tasks = [TaskStatistics(name=n, thread='main', run_time=0.0001, state=s) for n, s in self.plugins.items()]
            self.stats_pub.publish(Statistics2(thread_stats=[thread], task_stats=tasks))
            self.jdev_pub.publish(JointDeviceInfo(mask=self.mask, filter_active=self.filter_active, filter_cutoff_hz=self.cutoff))
            self.vbatt_pub.publish(Float32(data=48.0))
            self.iload_pub.publish(Float32(data=2.4))
            if self.fault_published != self.fault:
                self.joint_fault_diagnostics()
            for pub, values in zip(self.temp_pubs, (msg.temperature_motor, msg.temperature_driver)):
                pub.publish(CustomState(name=self.joint_names, value=values))
        self.tick_count += 1

    def joint_fault_diagnostics(self):
        """Joint fault state as XBot2's JointSafety publishes it (fault contract)."""
        life = self.fault_life
        code = 'mock_overtemperature'
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        for j in self.joint_names:
            values = {
                'fault_count': 1 if self.fault else 0,
                'occurrence_count': life['occurrences'],
                'last_fault_level': 2,
                'last_fault_detected_at': life['detected_at'],
                'last_fault_cleared_at': life['cleared_at'],
                'last_fault_chatter_count': 0,
            }
            msg.status.append(DiagnosticStatus(
                level=bytes([2 if self.fault else 0]), name=f'/xbot/joint/{j}/fault', hardware_id=j,
                message=f'ERROR: fault {code} active' if self.fault
                        else f'OK: last fault {code} cleared' if life['occurrences'] else 'OK: no faults',
                values=[KeyValue(key=k, value=f'{v:f}') for k, v in values.items()] + [
                    KeyValue(key='fault_report', value=code if self.fault else ''),
                    KeyValue(key='last_fault_report', value=code if life['occurrences'] else '')]))
        self.raw_diag.publish(msg)
        self.fault_published = self.fault

    def diagnostics(self):
        if not self.sensors:
            self.joint_fault_diagnostics()  # heartbeat
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [DiagnosticStatus(level=bytes([2 if self.fault else 0]),
            name='Mock/Perception' if self.sensors else 'Mock/Robot', hardware_id=self.get_name(),
            message='Injected mock fault' if self.fault else 'Mock hardware healthy',
            values=[KeyValue(key='uptime_s', value=str(round(time.monotonic() - self.started))),
                    KeyValue(key='simulated', value='true')])]
        self.diag.publish(msg)
        if not self.ready.exists():
            self.ready.write_text('ready\n')
        print(f'MOCK {self.get_name()} tick uptime={int(time.monotonic() - self.started)} fault={self.fault}', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--sensors', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = MockRobot(args.sensors)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.ready.unlink(missing_ok=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
