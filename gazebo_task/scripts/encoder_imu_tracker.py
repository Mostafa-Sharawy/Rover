import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, Int8
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

ENC_MIN = -32768                        
ENC_MAX = 32767                        
ENC_RANGE = ENC_MAX - ENC_MIN + 1      

LOW_WRAP = int(ENC_RANGE * 0.3 + ENC_MIN)
HIGH_WRAP = int(ENC_RANGE * 0.7 + ENC_MIN)

MOTION_STRAIGHT = 0
MOTION_RIGHT = 1
MOTION_LEFT = 2


class EncoderImuTracker(Node):

    def __init__(self):
        super().__init__('encoder_imu_tracker')

        self.meters_per_tick = 0.001  

        self.prev_raw = None     
        self.prev_total = 0      
        self.wrap_count = 0    

    
        self.motion = MOTION_STRAIGHT
        self.rot = 0              
        self.start_rot = 0       
        self.prev_rot = 0        

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_imu_time = None

        self.gyro_z = 0.0
        self.accel_x = 0.0
        self.accel_y = 0.0
        self.accel_z = 0.0

        self.ticks_sub = self.create_subscription(Int32, '/ticks', self.ticks_callback,10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.motion_sub = self.create_subscription(Int8, '/motion', self.motion_callback,10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.get_logger().info('Encoder + IMU Tracker Node Started.')

    def motion_callback(self, msg: Int8):
        """Save motion state (0=straight, 1=right, 2=left)."""
        self.motion = msg.data

    def imu_callback(self, msg: Imu):
        self.accel_x = msg.linear_acceleration.x
        self.accel_y = msg.linear_acceleration.y
        self.accel_z = msg.linear_acceleration.z

        self.gyro_z = msg.angular_velocity.z

        current_time = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (current_time - self.last_imu_time).nanoseconds / 1e9
            self.theta += self.gyro_z * dt
            self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.last_imu_time = current_time

    def publish_odom(self):
        now = self.get_clock().now().to_msg()
        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.angular.z = self.gyro_z
        self.odom_pub.publish(odom)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

    def ticks_callback(self, msg: Int32):
        raw = msg.data
        if self.prev_raw is None:
            self.prev_raw = raw
            self.prev_total = raw
            self.start_rot = raw
            return
        if raw < LOW_WRAP and self.prev_raw > HIGH_WRAP:
            self.wrap_count += 1        
        elif raw > HIGH_WRAP and self.prev_raw < LOW_WRAP:
            self.wrap_count -= 1       
        self.prev_raw = raw
        full_ticks = raw + self.wrap_count * ENC_RANGE
        if self.motion in (MOTION_RIGHT, MOTION_LEFT):  
            self.rot = (full_ticks - self.start_rot) + self.prev_rot
        else:                                           
            self.start_rot = full_ticks
            self.prev_rot = self.rot
        total_ticks = full_ticks - self.rot
        delta_ticks = total_ticks - self.prev_total
        self.prev_total = total_ticks

        if delta_ticks > 0:
            direction = 'FORWARD'
        elif delta_ticks < 0:
            direction = 'BACKWARD'
        else:
            direction = 'STOPPED'

        distance = delta_ticks * self.meters_per_tick
        self.x += distance * math.cos(self.theta)
        self.publish_odom()
        self.y += distance * math.sin(self.theta)

        motion_names = {MOTION_STRAIGHT: 'STRAIGHT', MOTION_RIGHT: 'RIGHT', MOTION_LEFT: 'LEFT'}
        self.get_logger().info(
            f'Dir: {direction:8s} | Motion: {motion_names.get(self.motion, "?"):8s} | '
            f'Wraps: {self.wrap_count} | Rot ticks: {self.rot} | '
            f'Pos: (x={self.x:.3f}m, y={self.y:.3f}m) | '
            f'Heading: {math.degrees(self.theta):.1f} deg | '
            f'Gyro Z: {self.gyro_z:.2f} rad/s | '
            f'Accel: (x={self.accel_x:.2f}, y={self.accel_y:.2f}) m/s^2'
        )


def main(args=None):
    rclpy.init(args=args)
    node = EncoderImuTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
