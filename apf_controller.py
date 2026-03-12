#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
import math

class APFNode(Node):
    def __init__(self):
        super().__init__('apf_node')
      # Declare dynamic goal parameters
        self.declare_parameter('goal_x', 1.0)
        self.declare_parameter('goal_y', 2.0)
        self.goal = [
            self.get_parameter('goal_x').value,
            self.get_parameter('goal_y').value
        ]

        # 发布速度
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 订阅位姿
        self.sub_odom = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        # 订阅激光
        self.sub_scan = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.timer = self.create_timer(0.1, self.control_loop)  # 10 Hz

        # 机器人状态
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # 激光数据
        self.scan_ranges = []

        # APF parameters
        self.k_att = 2.0
        self.k_rep = -0.015#-0.025 #-0.02
        self.rep_range = 0.3# 0.4
        self.max_linear = 0.2
        self.max_angular = 3.0

        # Path message
        self.path = Path()
        self.path.header.frame_id = 'map'

        # Timer tracking
        self.start_time = self.get_clock().now()
        self.goal_reached = False

    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    def scan_callback(self, msg):
        self.scan_ranges = msg.ranges
        self.scan_angle_min = msg.angle_min
        self.scan_angle_inc = msg.angle_increment

    def control_loop(self):
        # 吸引力
        dx = self.goal[0] - self.robot_x
        dy = self.goal[1] - self.robot_y

        fx_rep, fy_rep = 0.0, 0.0
       #init value of k_att_d
        k_att_d = self.k_att
        if self.scan_ranges:
            for i, r in enumerate(self.scan_ranges):
                #add dynamic k_att
                if r < self.rep_range+0.05:
                    k_att_d = 1.0

                if 0.05 < r < self.rep_range:
                    angle = self.scan_angle_min + i * self.scan_angle_inc + self.robot_yaw
                    rep = self.k_rep * (1.0/r - 1.0/self.rep_range) / (r*r)
                    fx_rep += rep * math.cos(angle)
                    fy_rep += rep * math.sin(angle)

        # Attractive force using dynamic k_att
        dx = self.goal[0] - self.robot_x
        dy = self.goal[1] - self.robot_y
        fx_att = k_att_d * dx #self.k_att * dx
        fy_att = k_att_d * dy #self.k_att * dy
    
         # 合力
        fx = fx_att + fx_rep
        fy = fy_att + fy_rep


        # 目标角度和角度误差
        target_angle = math.atan2(fy, fx)
        angle_error = math.atan2(math.sin(target_angle - self.robot_yaw),
                                 math.cos(target_angle - self.robot_yaw))

        # 速度控制
        msg = Twist()
        msg.linear.x = self.max_linear * max(0.0, math.cos(angle_error))
        msg.angular.z = max(-self.max_angular, min(self.max_angular, angle_error*1.0))

        self.pub.publish(msg)

    # Record path
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'map'
        pose.pose.position.x = self.robot_x
        pose.pose.position.y = self.robot_y
        pose.pose.orientation.w = 1.0
        self.path.header.stamp = pose.header.stamp
        self.path.poses.append(pose)
        self.pub_path.publish(self.path)

        # Check if goal is reached
        distance_to_goal = math.sqrt(dx**2 + dy**2)
        if distance_to_goal < 0.1 and not self.goal_reached:
            self.goal_reached = True
            end_time = self.get_clock().now()
            duration = (end_time - self.start_time).nanoseconds / 1e9  # seconds
            self.get_logger().info(f"Goal reached in {duration:.2f} seconds.")

def main(args=None):
    rclpy.init(args=args)
    node = APFNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
