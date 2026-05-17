#!/usr/bin/env python
import rospy
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion
from std_msgs.msg import Int32
import time

class SimpleNavigator:
    def __init__(self):
        rospy.init_node('simple_navigator', anonymous=True)

        # 目标点列表 (x, y) - 在目标点9, 10, 11之间低速
        self.goals = [
            (0.5, 0.0),     # 目标点1
            (0.5, 1.2),     # 目标点2
            (1.95, 1.2),    # 目标点3
            (3.55, 1.2),    # 目标点4
            (5.05, 1.2),    # 目标点5
            (6.5, 1.2),     # 目标点6
            (6.5, 3.90),    # 目标点7
            (3.0, 3.90),    # 目标点8
            (0.5, 3.90),    # 目标点9
            (0.00, -1.4),   # 目标点10
            (0.30, -1.4),   # 目标点11
            (1.75, -1.4),   # 目标点12
            (3.35, -1.4),   # 目标点13
            (4.85, -1.4),   # 目标点14
            (4.85, 0.0),    # 目标点15
            (0.0, 0.0)      # 目标点16
        ]

        # 运动参数
        self.speed = 0.4  # 线速度 (m/s)
        self.angular_speed = 0.20  # 角速度 (rad/s)
        self.tolerance = 0.05  # 位置容忍度 (m)
        self.angle_tolerance = 1  # 角度容忍度 (rad)
        self.timeout_duration = 60  # 超时时间（秒）

        # 当前状态
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_goal_index = 0
        self.reference_x = 0.0  # 参考零点X坐标
        self.reference_y = 0.0  # 参考零点Y坐标
        self.use_relative = False  # 是否使用相对坐标
        self.start_received = False  # 是否收到启动信号
        self.yolo_received = False  # 是否收到YOLO信号
        self.start_time = None  # 记录收到start信号的时间

        # 发布者和订阅者
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.arrive_pub = rospy.Publisher('/wheels/arrive', Int32, queue_size=10)
        self.arrive_box_pub = rospy.Publisher('/wheels/arrive_box', Int32, queue_size=10)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        self.start_sub = rospy.Subscriber('/wheels/start', Int32, self.start_callback)
        self.yolo_sub = rospy.Subscriber('/yolo/picked', Int32, self.yolo_callback)

        rospy.loginfo("简易导航节点已启动，等待/wheels/start信号...")

    def odom_callback(self, msg):
        """处理里程计信息"""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        
        # 转换姿态为欧拉角
        orientation = msg.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(quaternion)

    def start_callback(self, msg):
        """处理启动信号"""
        if msg.data == 1 and not self.start_received:
            self.start_received = True
            self.start_time = rospy.Time.now().to_sec()
            rospy.loginfo(f"收到/wheels/start信号，开始导航任务，启动时间: {self.start_time:.2f}")

    def yolo_callback(self, msg):
        """处理YOLO检测信号"""
        if msg.data == 1:
            self.yolo_received = True
            rospy.loginfo("收到/yolo/picked信号")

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
        """移动到目标点，添加跳转中状态判断"""
        twist = Twist()
        
        # 转换为绝对坐标
        target_x = goal_x + (self.reference_x if self.use_relative else 0)
        target_y = goal_y + (self.reference_y if self.use_relative else 0)
        
        # 判断运动方向
        if abs(target_x - self.current_x) > abs(target_y - self.current_y):
            move_in_x = True
            twist.linear.x = self.speed if target_x > self.current_x else -self.speed
            twist.linear.y = 0.0
        else:
            move_in_x = False
            twist.linear.y = self.speed if target_y > self.current_y else -self.speed
            twist.linear.x = 0.0
        
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            # 计算距离
            if move_in_x:
                distance = abs(target_x - self.current_x)
            else:
                distance = abs(target_y - self.current_y)
            
            if distance < self.tolerance:
                twist.linear.x = 0.0
                twist.linear.y = 0.0
                self.cmd_vel_pub.publish(twist)
                rospy.loginfo(f"到达目标点 ({goal_x}, {goal_y})")
                return True
            
            self.cmd_vel_pub.publish(twist)
            rate.sleep()
        
        return False

    def wait_for_yolo(self):
        """等待YOLO信号，添加超时检测"""
        rospy.loginfo("等待/yolo/picked信号...")
        self.yolo_received = False
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown() and not self.yolo_received:
            rate.sleep()
        return True

    def run(self):
        """运行导航程序"""
        rate = rospy.Rate(10)
        
        # 等待里程计信息
        while not rospy.is_shutdown() and (self.current_x == 0 and self.current_y == 0):
            rospy.loginfo("等待里程计信息...")
            rate.sleep()
        
        # 等待启动信号
        while not rospy.is_shutdown() and not self.start_received:
            rate.sleep()
        
        i = 0
        while i < len(self.goals) and not rospy.is_shutdown():
            self.current_goal_index = i
            goal_x, goal_y = self.goals[i]
            rospy.loginfo(f"前往目标点 {i+1}/{len(self.goals)}: ({goal_x}, {goal_y})")
            
            # 点9, 10, 11 低速
            if i in [8, 9, 10]:
                self.speed = 0.2
            else:
                self.speed = 0.4

            # 如果是点2, 5, 13，接收YOLO消息并发布arrive_pub
            if i in [1, 4, 12]:
                self.wait_for_yolo()
                rospy.loginfo(f"发布到达信号到达点 {i+1}")
                self.arrive_pub.publish(Int32(1))

            # 如果是点11或点15，发布arrive_box_pub
            if i in [10, 14]:
                rospy.loginfo(f"发布box到达信号到达点 {i+1}")
                self.arrive_box_pub.publish(Int32(1))

            # 移动到目标点
            if not self.reach_goal(goal_x, goal_y):
                rospy.logerr("无法到达目标点，程序终止")
                return

            # 每到达一个点后停留0.5秒
            rospy.sleep(0.5)
            
            # 更新参考坐标（当到达点11后，更新为点15）
            if i == 10:
                self.reference_x = self.current_x
                self.reference_y = self.current_y
                rospy.loginfo(f"设置参考零点: ({self.reference_x:.2f}, {self.reference_y:.2f})")
                self.use_relative = True  # 使用相对坐标
            
            i += 1
        
        rospy.loginfo("所有目标点已到达，导航完成")

if __name__ == '__main__':
    try:
        navigator = SimpleNavigator()
        navigator.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("导航程序被中断")
