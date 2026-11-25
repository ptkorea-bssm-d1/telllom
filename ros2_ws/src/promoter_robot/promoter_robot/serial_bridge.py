"""시리얼 브리지 노드: /cmd_vel -> "V v w",  "O L R" -> /odom + TF(odom -> base_footprint) + /joint_states.

docs/02-firmware.md 8절의 "ROS 쪽 시리얼 노드".

실행 예:
  ros2 run promoter_robot serial_bridge --ros-args -p port:=/dev/ttyACM0
"""
import math
import threading
import time

import rclpy
import serial
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from promoter_robot.diff_drive import (
    DiffDriveOdometry,
    DriveGeometry,
    format_cmd,
    parse_counts,
    yaw_to_quaternion,
)


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        p = self.declare_parameter
        self.port = p('port', '/dev/ttyACM0').value
        self.baud = p('baud', 115200).value
        geom = DriveGeometry(
            wheel_radius=p('wheel_radius', 0.075).value,
            track_width=p('track_width', 0.30).value,
            gear_ratio=p('gear_ratio', 24.0).value,
            enc_cpr=p('enc_cpr', 38.0).value,
        )
        self.send_rate = p('send_rate', 20.0).value          # Hz. 펌웨어 타임아웃(500 ms)보다 충분히 자주
        self.cmd_timeout = p('cmd_timeout', 0.5).value       # s. cmd_vel 이 끊기면 0 을 보냄
        self.max_lin = p('max_linear', 0.3).value            # m/s. 첫 테스트 제한 (teleop.py 와 동일)
        self.max_ang = p('max_angular', 1.0).value           # rad/s (teleop.py MAX_ANG 과 동일)
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.publish_tf = p('publish_tf', True).value
        self.use_stamped = p('cmd_vel_stamped', False).value  # Kilted 이후 Nav2 는 TwistStamped 가 기본
        self.left_joint = p('left_wheel_joint', 'left_wheel_joint').value
        self.right_joint = p('right_wheel_joint', 'right_wheel_joint').value

        self.geom = geom
        self.odom = DiffDriveOdometry(geom)
        self.get_logger().info(
            f'port={self.port} baud={self.baud} track={geom.track_width} r={geom.wheel_radius} '
            f'count/rev={geom.counts_per_wheel_rev:.0f} m/count={geom.meters_per_count:.4e}')

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        if self.use_stamped:
            self.create_subscription(TwistStamped, 'cmd_vel', lambda m: self.on_cmd(m.twist), 10)
        else:
            self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        self.lock = threading.Lock()
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = 0.0
        self.ser = None
        self.running = True

        self.create_timer(1.0 / self.send_rate, self.send_cmd)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()

    # ---------- PC -> 보드 ----------
    def on_cmd(self, msg: Twist):
        with self.lock:
            self.cmd_v = max(-self.max_lin, min(self.max_lin, msg.linear.x))
            self.cmd_w = max(-self.max_ang, min(self.max_ang, msg.angular.z))
            self.last_cmd_time = time.monotonic()

    def send_cmd(self):
        with self.lock:
            if time.monotonic() - self.last_cmd_time > self.cmd_timeout:
                self.cmd_v = self.cmd_w = 0.0
            v, w = self.cmd_v, self.cmd_w
            ser = self.ser
        if ser is None:
            return
        try:
            ser.write(format_cmd(v, w))
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'write failed: {e}')
            self.close_serial()

    # ---------- 보드 -> PC ----------
    def open_serial(self):
        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.2)
        except (serial.SerialException, OSError) as e:
            self.get_logger().warn(f'cannot open {self.port}: {e} (1 s 후 재시도)', throttle_duration_sec=5.0)
            return None
        self.get_logger().info(f'opened {self.port}')
        ser.reset_input_buffer()
        self.odom.reset_reference()   # Uno 리셋으로 카운트가 0부터 다시 시작
        return ser

    def close_serial(self):
        with self.lock:
            ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def read_loop(self):
        buf = b''
        while self.running and rclpy.ok():
            if self.ser is None:
                ser = self.open_serial()
                if ser is None:
                    time.sleep(1.0)
                    continue
                with self.lock:
                    self.ser = ser
                buf = b''
            try:
                # 최소 1바이트를 기다린 뒤(최대 timeout) 도착한 만큼만 읽는다.
                # read(256) 처럼 고정 크기로 읽으면 줄이 몰려 들어와 속도 계산이 튄다.
                chunk = self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                self.get_logger().warn(f'read failed: {e}')
                self.close_serial()
                continue
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b'\n')
            for raw in lines:
                line = raw.decode(errors='ignore')
                counts = parse_counts(line)
                if counts is not None:
                    self.on_counts(*counts)
                elif line.startswith('E'):     # 펌웨어 방향 불일치 보호로 모터 정지 (docs/02 7절)
                    self.get_logger().error(f'firmware fault: {line.strip()} (모터 정지, 리셋 필요)',
                                            throttle_duration_sec=5.0)

    def on_counts(self, left: int, right: int):
        now = self.get_clock().now()
        updated = self.odom.update(left, right, now.nanoseconds * 1e-9)
        stamp = now.to_msg()

        js = JointState()
        js.header.stamp = stamp
        js.name = [self.left_joint, self.right_joint]
        js.position = [self.geom.wheel_angle(left), self.geom.wheel_angle(right)]
        self.joint_pub.publish(js)

        if not updated:
            return
        o = self.odom
        q = yaw_to_quaternion(o.yaw)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = o.x
        msg.pose.pose.position.y = o.y
        (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
         msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = q
        msg.twist.twist.linear.x = o.v
        msg.twist.twist.angular.z = o.w
        # 대각 공분산 (대략값). 2D 에서 쓰지 않는 z/roll/pitch 는 크게
        big = 1e3
        msg.pose.covariance = _diag([0.01, 0.01, big, big, big, 0.05])
        msg.twist.covariance = _diag([0.01, big, big, big, big, 0.05])
        self.odom_pub.publish(msg)

        if self.tf_pub is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = o.x
            t.transform.translation.y = o.y
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = q
            self.tf_pub.sendTransform(t)

    def shutdown(self):
        """종료 전 정지 명령을 보낸다."""
        self.running = False
        with self.lock:
            ser = self.ser
        if ser is not None:
            try:
                ser.write(format_cmd(0.0, 0.0))
                ser.flush()
            except Exception:
                pass
        self.close_serial()


def _diag(values):
    cov = [0.0] * 36
    for i, v in enumerate(values):
        cov[i * 6 + i] = v
    return cov


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
