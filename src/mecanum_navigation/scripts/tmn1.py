#!/usr/bin/env python3
import rospy
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion
import time

class SimpleNavigator:
    def __init__(self):
        rospy.init_node('simple_navigator', anonymous=True)

        self.goals = [
            (-1.39, 0.0),#1
            (-1.39, -0.75),#2
            (-0.3, -0.75),#3
            (-0.3, -2.25),#4
            (-1.39, -2.25),#5
            (-0.3, -2.25),#6
            (-0.3, -6.9),#7
            (-3.9, -6.9),#8
            (-3.9, -0.5),#9
            (-4.35, -0.5),#10
            (-4.35, -0.1),#11
        ]
        # 运动参数
        self.speed = 0.4  # 默认速度 (m/s)
        self.tolerance = 0.06

        # 当前状态
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_goal_index = 0
        self.start_time = None  # 记录收到start信号的时间

        # 发布者和订阅者
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)

        rospy.loginfo("简易导航节点已启动，等待/odom消息...")

    def odom_callback(self, msg):
        """处理里程计信息"""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        # 转换姿态为欧拉角
        orientation = msg.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(quaternion)

    def euclidean_distance(self, goal_x, goal_y):
        """计算当前坐标和目标点之间的欧几里得距离"""
        return math.sqrt((goal_x - self.current_x) ** 2 + (goal_y - self.current_y) ** 2)

    def publish_velocity(self, x, y, duration):
        """发布指定速度并保持指定时间"""
        twist = Twist()
        twist.linear.x = x
        twist.linear.y = y
        twist.angular.z = 0.0
        start_time = rospy.Time.now()
        rate = rospy.Rate(10)
        rospy.loginfo(f"发布速度指令: x={x}, y={y}，持续{duration}秒")
        
        while (rospy.Time.now() - start_time).to_sec() < duration and not rospy.is_shutdown():
            self.cmd_vel_pub.publish(twist)
            rate.sleep()
        
        # 停止运动
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        self.cmd_vel_pub.publish(twist)
        rospy.loginfo("速度指令结束")

    def reach_goal(self, goal_x, goal_y):
        """移动到目标点"""
        twist = Twist()

        # 初始化目标位置
        target_x = goal_x
        target_y = goal_y

        # 计算欧几里得距离并判断是否到达目标点
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown():
            distance = self.euclidean_distance(target_x, target_y)
            rospy.loginfo(f"当前距离目标点 ({goal_x}, {goal_y}): {distance} m")

            # 如果距离小于容忍度，则认为到达目标
            if distance < self.tolerance:
                rospy.loginfo(f"到达目标点 ({goal_x}, {goal_y})")
                twist.linear.x = 0.0
                twist.linear.y = 0.0
                self.cmd_vel_pub.publish(twist)
                rospy.sleep(0.5)  # 停止0.5秒
                return True
            
            # 向目标点移动
            if distance > 0:
                twist.linear.x = self.speed * (target_x - self.current_x) / distance
                twist.linear.y = self.speed * (target_y - self.current_y) / distance
            else:
                twist.linear.x = 0.0
                twist.linear.y = 0.0

            self.cmd_vel_pub.publish(twist)
            rate.sleep()

        return False

    def run(self):
        """运行导航程序"""
        rate = rospy.Rate(10)
        
        # 等待里程计信息
        while not rospy.is_shutdown() and (self.current_x == 0 and self.current_y == 0):
            rospy.loginfo("等待里程计信息...")
            rate.sleep()

        for i in range(len(self.goals)):
            goal_x, goal_y = self.goals[i]

            # 点9到点10、点10到点11的平移速度为0.1m/s
            if i in [ 9, 10]:  #点9到点10, 点10到点11
                self.speed = 0.1
            else:
                self.speed = 0.4

            # 到达目标点
            rospy.loginfo(f"目标点 {i}: {goal_x}, {goal_y}")
            if not self.reach_goal(goal_x, goal_y):
                rospy.logerr("无法到达目标点，程序终止")
                return

if __name__ == '__main__':
    try:
        navigator = SimpleNavigator()
        navigator.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("导航程序被中断")
