#!/usr/bin/env python3
import rospy
import math
import time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion

class SimpleNavigatorTest:
    def __init__(self):
        rospy.init_node('simple_navigator_test', anonymous=True)

        # 目标点数据 (x, y, angle)
        self.goals = [
            (-1.39, 0.0, 0.0),
            (-1.39, -0.75, 0.0),
            (-0.3, -0.75, 0.0),
            (-0.3, -2.25, 0.0),
            (-1.39, -2.25, 0.0),
            (-0.3, -2.25, 0.0),
            (-0.3, -6.9, 0.0),
            (-3.825, -6.9, 90.0),
            (-3.825, -0.36, 90.0)
        ]

        # 参数
        self.speed = 0.3           # 线速度
        self.angular_speed = 0.3   # 角速度
        self.tolerance = 0.05      # 位置容忍度
        self.angle_tolerance = 0.03

        # 状态
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        # 通信
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)

    def odom_callback(self, msg):
        """处理里程计"""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        orientation = msg.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(quaternion)

    def reach_goal(self, goal_x, goal_y):
        """移动到目标点"""
        twist = Twist()
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            dx = goal_x - self.current_x
            dy = goal_y - self.current_y
            distance = math.sqrt(dx**2 + dy**2)

            if distance < self.tolerance:
                twist.linear.x = 0.0
                twist.linear.y = 0.0
                self.cmd_vel_pub.publish(twist)
                rospy.loginfo(f"到达目标点 ({goal_x:.2f}, {goal_y:.2f})")
                return True

            # 简单走直线
            if abs(dx) > abs(dy):
                twist.linear.x = self.speed if dx > 0 else -self.speed
                twist.linear.y = 0.0
            else:
                twist.linear.y = self.speed if dy > 0 else -self.speed
                twist.linear.x = 0.0

            self.cmd_vel_pub.publish(twist)
            rate.sleep()

    def rotate_to_angle(self, target_angle):
        """旋转到目标角度"""
        rospy.loginfo(f"旋转到目标角度: {target_angle}")
        twist = Twist()
        rate = rospy.Rate(10)

        while not rospy.is_shutdown():
            error = target_angle - self.current_yaw
            error = (error + math.pi) % (2 * math.pi) - math.pi  # 归一化 [-pi, pi]

            if abs(error) < self.angle_tolerance:
                twist.angular.z = 0.0
                self.cmd_vel_pub.publish(twist)
                rospy.loginfo("旋转完成")
                return

            twist.angular.z = self.angular_speed if error > 0 else -self.angular_speed
            self.cmd_vel_pub.publish(twist)
            rate.sleep()

    def run(self):
        """运行"""
        rate = rospy.Rate(10)
        rospy.loginfo("等待里程计...")
        while not rospy.is_shutdown() and self.current_x == 0 and self.current_y == 0:
            rate.sleep()

        for i, (x, y, angle) in enumerate(self.goals):
            rospy.loginfo(f"前往目标点 {i+1}: ({x}, {y})，目标角度：{angle}")
            self.reach_goal(x, y)

            # 到点后旋转到指定角度
            self.rotate_to_angle(angle)

            # 停止1秒
            rospy.loginfo("等待1秒")
            rospy.sleep(1.0)

        rospy.loginfo("所有目标点完成")

if __name__ == '__main__':
    try:
        nav = SimpleNavigatorTest()
        nav.run()
    except rospy.ROSInterruptException:
        pass
