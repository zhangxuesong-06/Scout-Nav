"""Explore the occupancy grid, roam when its boundary stabilizes, and yield to RGB-D targets."""
from collections import deque
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Int64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from .frontier_explore import FrontierExplore
from .map_roam import FreeMap, Roam, angle


class SimulationClockRewound(Exception):
    """Exit the mission after Gazebo resets the simulation timeline."""


def simulation_domain():
    return os.environ.get('ROS_DOMAIN_ID') in {'42', *(str(n) for n in range(190, 200))}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def clamp(value, limit):
    return max(-limit, min(value, limit))


def fresh_vision(now, sim_seconds, received, image_stamp):
    return received is not None and now - received < .6 and -.08 <= sim_seconds - image_stamp <= .6


class Mission:
    """Give priority to mapping reachable frontiers while no fruit target owns motion."""
    def __init__(self, wander=True, wander_speed=.12):
        self.explore = FrontierExplore()
        self.tracking = False
        self.tracked_id = None
        self.resume_at = 0.
        self.cancelled_target_id = None
        self.cancel_until = 0.
        self.closed = False
        self.roam = Roam(wander_speed) if wander else None
        self.grid = None

    def cancel_target(self, now):
        if self.tracked_id is None:
            return None
        self.cancelled_target_id = self.tracked_id
        self.tracking = False
        self.tracked_id = None
        self.cancel_until = now + .5
        return self.cancelled_target_id

    def step(self, now, pose, vision, ready, slam_frame=None, clock=None):
        if not ready:
            self.explore.suspend()
            self.tracking = False
            self.tracked_id = None
            if self.roam:
                self.roam.reset()
            self.resume_at = now + .5
            return 'waiting_for_inputs', 0., 0.
        if now < self.cancel_until:
            return 'target_cancelled', 0., 0.
        if self.closed and self.grid is not None:
            self.explore.refresh(pose, self.grid)
            if self.explore.pending:
                # A new opening was observed while roaming. Resume mapping.
                self.closed = self.explore.closed = False
                self.explore.suspend()
                if self.roam:
                    self.roam.reset()
                return 'map_reopened', 0., 0.
        if vision and vision['selected_id'] not in (None, self.cancelled_target_id):
            valid = vision['control_state'] in ('following', 'distance_hold')
            if not self.tracking or self.tracked_id != vision['selected_id']:
                if not valid:
                    return 'target_lost', 0., 0.
                self.tracking = True
                self.tracked_id = vision['selected_id']
                self.explore.suspend()
                if self.roam:
                    self.roam.reset()
                return 'target_acquired', 0., 0.
            if not valid:
                return 'target_lost', 0., 0.
            if vision['control_state'] == 'distance_hold':
                return 'distance_hold', 0., 0.
            linear, angular = vision['command']
            speed, turn = max(0., min(linear, .14)), clamp(angular, .35)
            if (speed or turn) and (self.grid is None or not self.grid.motion_clear(pose, speed, turn)):
                return 'follow_blocked_by_map', 0., 0.
            return 'following', speed, turn
        if self.tracking:
            self.tracking = False
            self.tracked_id = None
            self.resume_at = now + .5
        if now < self.resume_at:
            return ('stopping_before_wander' if self.closed and self.roam else 'stopping_before_mapping'), 0., 0.
        if self.closed:
            return self.roam.step(now, pose, self.grid) if self.roam else ('map_closed', 0., 0.)
        command = self.explore.step(now, pose, self.grid, slam_frame, clock)
        self.closed = self.explore.closed
        return command


class MappingMission(Node):
    def __init__(self):
        super().__init__('mapping_mission', namespace='scout_sim')
        if not simulation_domain() or not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Mapping mission requires sim_env.bash and use_sim_time:=true')
        from rtabmap_msgs.msg import Info

        self.declare_parameter('vision_enabled', True)
        self.declare_parameter('wander', True)
        self.declare_parameter('wander_speed', .12)
        self.vision_enabled = self.get_parameter('vision_enabled').value
        speed = self.get_parameter('wander_speed').value
        if not 0 < speed <= .15:
            raise ValueError('wander_speed must be in (0, 0.15] m/s')
        self.mission = Mission(self.get_parameter('wander').value, speed)
        self.last_odom = self.last_slam = self.last_vision = None
        self.last_reason = None
        self.vision = None
        self.grid_ready = False
        self.last_state = None
        self.last_status = 0.
        self.visited_odom = deque(maxlen=200)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.odom_pub = self.create_publisher(Odometry, '/scout_sim/mapping_odom', 10)
        self.odom_tf = TransformBroadcaster(self)
        self.subscriptions_keepalive = [
            self.create_subscription(Odometry, '/scout_sim/ground_truth', self.odometry, 5),
            self.create_subscription(Info, '/scout/rtabmap/info', self.slam, 5),
            self.create_subscription(OccupancyGrid, '/map', self.map_update,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]
        if self.vision_enabled:
            self.subscriptions_keepalive.append(self.create_subscription(
                String, '/scout/follow_targets', self.target, 5))
            self.cancelled_target_pub = self.create_publisher(
                Int64, 'cancelled_target', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.cancel_follow_service = self.create_service(Trigger, 'cancel_follow', self.cancel_follow)
        self.commands = self.create_publisher(Twist, '/scout_sim/cmd_vel', 1)
        self.status = self.create_publisher(String, '/scout_sim/mapping_state', 1)
        self.clock_rewound = False
        self.clock_jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(seconds=-.1), on_clock_change=False),
            post_callback=self.clock_jump)
        self.create_timer(.05, self.tick, clock=Clock())  # stop even if /clock pauses

    def clock_jump(self, _jump):
        self.clock_rewound = True

    def odometry(self, msg):
        if msg.header.frame_id != 'world' or msg.child_frame_id != 'base_link':
            return
        pose = msg.pose.pose
        current = (pose.position.x, pose.position.y, yaw(pose.orientation))
        if not all(map(math.isfinite, current)):
            return
        if (not self.visited_odom or math.dist(self.visited_odom[-1][:2], current[:2]) >= .10
                or abs(angle(self.visited_odom[-1][2] - current[2])) >= .40):
            self.visited_odom.append(current)
        # Explicit ideal odometry for this simulation benchmark. Keep wheel odom
        # available on its original topic for independent comparison.
        msg.header.frame_id = 'mapping_odom'
        t = TransformStamped(header=msg.header, child_frame_id='base_link')
        t.transform.translation.x = pose.position.x
        t.transform.translation.y = pose.position.y
        t.transform.translation.z = pose.position.z
        t.transform.rotation = pose.orientation
        self.odom_tf.sendTransform(t)
        self.odom_pub.publish(msg)
        self.last_odom = time.monotonic(), Time.from_msg(msg.header.stamp).nanoseconds

    def slam(self, msg):
        self.last_slam = time.monotonic(), Time.from_msg(msg.header.stamp).nanoseconds

    def map_update(self, msg):
        info = msg.info
        try:
            if msg.header.frame_id != 'map':
                raise ValueError('Expected map frame')
            p = info.origin.position
            self.mission.grid = FreeMap(msg.data, info.width, info.height, info.resolution,
                                        (p.x, p.y, yaw(info.origin.orientation)), traversed=self.in_map(self.visited_odom))
        except ValueError:
            self.mission.grid = None
        self.grid_ready = self.mission.grid is not None

    def in_map(self, poses):
        try:
            tf = self.buffer.lookup_transform('map', 'mapping_odom', Time()).transform
        except TransformException:
            return []
        heading = yaw(tf.rotation)
        c, s = math.cos(heading), math.sin(heading)
        return [(tf.translation.x + c*x - s*y, tf.translation.y + s*x + c*y, a + heading)
                for x, y, a in poses]

    def target(self, msg):
        try:
            v = json.loads(msg.data)
            linear, angular = v['command']
            selected = v['selected_id']
            if (not math.isfinite(linear) or not math.isfinite(angular)
                    or not math.isfinite(v['image_stamp'])
                    or (selected is not None and (type(selected) is not int or not 0 <= selected < 2**63))
                    or 'control_state' not in v):
                return
        except (TypeError, ValueError, KeyError):
            return
        self.last_vision, self.vision = time.monotonic(), v

    def cancel_follow(self, _request, response):
        target_id = self.mission.cancel_target(time.monotonic())
        if target_id is None:
            response.message = 'No active follow target.'
            return response
        self.commands.publish(Twist())
        self.cancelled_target_pub.publish(Int64(data=target_id))
        response.success = True
        response.message = f'Cancelled follow target ID {target_id}.'
        return response

    def pose(self, stamp=Time()):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', stamp).transform
            p = (t.translation.x, t.translation.y, yaw(t.rotation))
            return p if all(map(math.isfinite, p)) else None
        except TransformException:
            return None

    def tick(self):
        if self.clock_rewound:
            self.commands.publish(Twist())
            self.get_logger().error('Simulation clock moved backwards; stopping this mapping run. '
                                    'Restart the launch to rebuild TF and open a fresh map database.')
            # Unwind spin before shutdown; the executor is still running this callback.
            raise SimulationClockRewound()
        now, sim = time.monotonic(), self.get_clock().now().nanoseconds
        pose = self.pose()
        vision_ok = (not self.vision_enabled or (self.vision is not None and fresh_vision(
            now, sim * 1e-9, self.last_vision, self.vision['image_stamp'])))
        odom_ok = (self.last_odom is not None and now - self.last_odom[0] < .45
                   and 0 <= sim - self.last_odom[1] < 450_000_000)
        slam_ok = (self.last_slam is not None and now - self.last_slam[0] < 5.
                   and -.1 <= (sim - self.last_slam[1]) * 1e-9 < 3.)
        ready = bool(sim and pose and odom_ok and slam_ok and self.grid_ready)
        state, linear, angular = self.mission.step(now, pose, self.vision if vision_ok else None,
                                                   ready, self.last_slam[1] * 1e-9 if slam_ok else None, sim * 1e-9)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = linear, angular
        self.commands.publish(cmd)
        changed = state != self.last_state
        reason = self.mission.roam.reason if self.mission.roam else None
        diagnostic = (reason, self.mission.explore.reason)
        if changed or diagnostic != self.last_reason:
            self.get_logger().info(f'{state}: frontiers={self.mission.explore.pending}'
                                   f' explore_reason={self.mission.explore.reason} wander_reason={reason}')
        self.last_reason = diagnostic
        self.last_state = state
        if changed or now - self.last_status > .4:
            self.status.publish(String(data=json.dumps(dict(
                state=state, pose=pose,
                frontier_count=self.mission.explore.pending,
                frontier_goal=self.mission.explore.viewpoint,
                scan_goal=self.mission.explore.scan_tracker.goal,
                explore_reason=self.mission.explore.reason,
                known_free_area_m2=round(self.mission.explore.known_area, 2),
                phase='closed_map' if self.mission.closed else 'mapping',
                wander_goal=self.mission.roam.goal if self.mission.roam else None,
                wander_reason=self.mission.roam.reason if self.mission.roam else None,
                detected_ids=[det['id'] for det in self.vision.get('targets', [])] if vision_ok and self.vision else [],
                selected_id=self.mission.tracked_id if vision_ok else None,
                cancelled_target_id=self.mission.cancelled_target_id,
                command=[linear, angular], vision_ready=bool(vision_ok), odom_ready=bool(odom_ok),
                slam_ready=bool(slam_ok), map_ready=self.grid_ready))))
            self.last_status = now


def main():
    rclpy.init()
    node = None
    try:
        node = MappingMission()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SimulationClockRewound):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.commands.publish(Twist())
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
