import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32

WHEEL_RADIUS = 0.1
METERS_PER_TICK = 0.001

class JointToTicks(Node):
    def __init__(self):
        super().__init__('joint_to_ticks')
        self.pub = self.create_publisher(Int32, '/ticks', 10)
        self.create_subscription(JointState, '/joint_states', self.cb, 10)

    def cb(self, msg):
        try:
            left = msg.position[msg.name.index('left_wheel_joint')]
            right = msg.position[msg.name.index('right_wheel_joint')]
        except ValueError:
            return
        avg = (left + right) / 2.0
        ticks = int(avg * WHEEL_RADIUS / METERS_PER_TICK)
        ticks = (ticks + 32768) % 65536 - 32768
        self.pub.publish(Int32(data=ticks))
        
def main():
    rclpy.init()
    node = JointToTicks()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
