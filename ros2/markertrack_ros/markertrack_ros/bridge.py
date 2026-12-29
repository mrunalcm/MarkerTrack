"""ROS 2 node that publishes what the MarkerTrack iPhone app streams."""
import math
import socket
import threading

import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped, Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .protocol import ClockMatcher, decode, q_inv, q_mul, q_unit, rotate

COLORS = {'red': (0.9, 0.1, 0.1), 'yellow': (0.95, 0.85, 0.1), 'green': (0.1, 0.7, 0.25), 'blue': (0.1, 0.3, 0.9), 'magenta': (0.9, 0.15, 0.6)}


def xyz(kind, v):
    return kind(x=v[0], y=v[1], z=v[2])


def quat(q):
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


def own_address():
    """This PC's address on the local network. Connecting a UDP socket sends nothing."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            s.connect(('10.255.255.255', 1))
            return s.getsockname()[0]
        except OSError:
            return None


class Bridge(Node):
    def __init__(self):
        super().__init__('markertrack')
        def param(name, default):
            return self.declare_parameter(name, default).value
        port = param('port', 5005)
        self.world = param('world_frame', 'world')
        self.camera = param('camera_frame', 'iphone_camera')
        self.robot = param('robot_frame', 'markertrack_robot')
        self.tf = TransformBroadcaster(self) if param('publish_tf', True) else None
        # Off by default: a guess about something hidden should not reach a controller as if it were a measurement.
        self.predicted = param('publish_predicted', False)
        # The app's own uncertainty leaves out constant errors such as a wrong ruler measurement.
        self.min_sigma = param('min_position_sigma', 0.01)
        self.min_angle_sigma = param('min_angle_sigma', 0.02)
        self.align = q_unit(param('robot_alignment', [0.0, 0.0, 0.0, 1.0]))

        self.pose_pub = self.create_publisher(PoseStamped, '~/pose', 10)
        self.odom_pub = self.create_publisher(Odometry, '~/odom', 10)
        self.distance_pub = self.create_publisher(Float64, '~/distance', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '~/markers', 10)
        self.point_pubs = {}
        self.create_service(Trigger, '~/align', self.on_align)
        self.create_timer(2.0, self.watchdog)

        self.clock_match = ClockMatcher()
        self.body_q = None
        self.received = 0
        self.connected = False
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('', port))
        self.sock.settimeout(0.2)
        self.running = True
        self.thread = threading.Thread(target=self.receive, daemon=True)
        self.thread.start()
        self.get_logger().info(f'In the app, open Setup > ROS 2 and enter address {own_address() or "<this PC>"}, port {port}')

    def close(self):
        self.running = False
        self.thread.join()
        self.sock.close()

    def receive(self):
        while self.running:
            try:
                packet, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            arrival = self.get_clock().now().nanoseconds * 1e-9
            try:
                frame = decode(packet)
            except ValueError as e:
                self.get_logger().warning(str(e), throttle_duration_sec=5.0)
                continue
            stamp = self.clock_match.stamp(frame['t'], arrival)
            if stamp is None:
                continue
            self.received += 1
            try:
                self.publish(frame, Time(nanoseconds=int(stamp * 1e9)).to_msg())
            except Exception:
                if self.running and rclpy.ok():
                    raise

    def watchdog(self):
        now = self.received > 0
        if now != self.connected:
            if now:
                self.get_logger().info('Receiving data from the iPhone')
            else:
                self.get_logger().warning('No data from the iPhone')
        self.connected, self.received = now, 0

    def on_align(self, _, response):
        """Makes the robot's present orientation the zero orientation."""
        if self.body_q is None:
            response.success, response.message = False, 'The robot is not being tracked'
            return response
        self.align = q_inv(self.body_q)
        response.success = True
        response.message = 'To keep this, start the node with: -p robot_alignment:=[' + ', '.join(f'{c:.5f}' for c in self.align) + ']'
        return response

    def publish(self, frame, stamp):
        cam_p, cam_q = frame['camera']
        transforms = [self.transform(stamp, self.camera, cam_p, cam_q)]
        body = frame['body']
        ok = body is not None and (body['status'] == 'visible' or self.predicted)
        self.body_q = body['q'] if ok else None
        if ok:
            q = q_unit(q_mul(body['q'], self.align))
            transforms.append(self.transform(stamp, self.robot, body['p'], q))
            self.publish_body(stamp, body, q)
            self.distance_pub.publish(Float64(data=math.dist(body['p'], cam_p)))
        if self.tf:
            self.tf.sendTransform(transforms)
        self.publish_markers(stamp, frame['markers'])

    def transform(self, stamp, child, p, q):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, self.world, child
        t.transform.translation, t.transform.rotation = xyz(Vector3, p), quat(q)
        return t

    def publish_body(self, stamp, body, q):
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, self.world
        pose.pose.position, pose.pose.orientation = xyz(Point, body['p']), quat(q)
        self.pose_pub.publish(pose)

        o = Odometry()
        o.header, o.child_frame_id, o.pose.pose = pose.header, self.robot, pose.pose
        # nav_msgs/Odometry wants velocities in the robot's own frame.
        o.twist.twist.linear = xyz(Vector3, rotate(q_inv(q), body['v']))
        o.twist.twist.angular = xyz(Vector3, rotate(q_inv(q), body['w']))
        # The app reports the length of the three-axis error; ROS wants variances per axis.
        pos = max(self.min_sigma, body['sigma'] / math.sqrt(3)) ** 2
        ang = max(self.min_angle_sigma, body['angle_sigma'] / math.sqrt(3)) ** 2
        for i in range(3):
            o.pose.covariance[i * 7], o.pose.covariance[(i + 3) * 7] = pos, ang
            o.twist.covariance[i * 7], o.twist.covariance[(i + 3) * 7] = 0.05 ** 2, 0.1 ** 2
        self.odom_pub.publish(o)

    def publish_markers(self, stamp, markers):
        out = MarkerArray()
        for m in markers:
            shown = Marker()
            shown.header.stamp, shown.header.frame_id = stamp, self.world
            shown.ns, shown.id = 'markertrack', m['id']
            good = m['p'] is not None and not m['uncertain'] and (m['status'] in ('visible', 'fromBody') or self.predicted)
            if not good:
                shown.action = Marker.DELETE
                out.markers.append(shown)
                continue
            shown.type, shown.action = Marker.SPHERE, Marker.ADD
            shown.pose.position = xyz(Point, m['p'])
            shown.scale = Vector3(x=0.04, y=0.04, z=0.04)
            shown.color.r, shown.color.g, shown.color.b = COLORS.get(m['color'], (1.0, 1.0, 1.0))
            shown.color.a = 1.0 if m['status'] == 'visible' else 0.4
            out.markers.append(shown)
            if m['id'] not in self.point_pubs:
                self.point_pubs[m['id']] = self.create_publisher(PointStamped, f"~/marker_{m['id']}/point", 10)
            self.point_pubs[m['id']].publish(PointStamped(header=shown.header, point=shown.pose.position))
        self.markers_pub.publish(out)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
