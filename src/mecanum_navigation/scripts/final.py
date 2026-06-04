#!/usr/bin/env python3

import rospy
import math
import time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion
from std_msgs.msg import Int32


class AdvancedNavigator:
    def __init__(self):
        rospy.init_node('advanced_navigator', anonymous=True)
        
        self.goals = [
            (-1.17, 0, 0),
            (-1.17, -0.60, 0),
            (-0.13, -0.60, 0),
            (-0.13, -2.08, 0),
            (-1.12, -2.10, 0),
            (-0.13, -2.25, 0),
            (-0.13, -3.58, 0),
            (-1.105, -3.56, 0),
            (-0.13, -3.58, 0),
            (-0.13, -5.08, 0),
            (-1.085, -5.08, 0),
            (-0.13, -5.08, 0),
            (-0.13, -6.75, 0),
            (-4.05, -6.75, 1.5708),
            (-4.05, -0.13, 1.5708),
            (-4.05, -0.03, 1.5708),
            (-4.05, 0.07, 1.5708)
        ]
        
        self.speed = 0.2  # 默认速度
        self.angular_speed = 0.1
        self.tolerance = 0.05
        self.angle_tolerance = 0.06
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.start_received = False
        self.yolo_received = False
        
        self.cmd_vel_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
        self.arrive_pub = rospy.Publisher('/wheels/arrive', Int32, queue_size=10)
        self.arrive_box_pub = rospy.Publisher('/wheels/arrive_box', Int32, queue_size=10)
        self.theory_pub = rospy.Publisher('/theory_position', Int32, queue_size=10)
        self.odom_sub = rospy.Subscriber('/odom', Odometry, self.odom_callback)
        self.start_sub = rospy.Subscriber('/wheels/start', Int32, self.start_callback)
        self.yolo_sub = rospy.Subscriber('/yolo/picked', Int32, self.yolo_callback)
        
        rospy.loginfo("导航节点已启动，等待/start信号...")
    
    def odom_callback(self, msg):
        if rospy.is_shutdown():
            return
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        orientation = msg.pose.pose.orientation
        quaternion = [orientation.x, orientation.y, orientation.z, orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(quaternion)
    
    def start_callback(self, msg):
        if rospy.is_shutdown():
            return
        if msg.data == 1 and not self.start_received:
            self.start_received = True
            rospy.loginfo("收到/start信号，开始导航任务")
    
    def yolo_callback(self, msg):
        if rospy.is_shutdown():
            return
        if msg.data == 1:
            self.yolo_received = True
            rospy.loginfo("收到/yolo/picked信号")
    
    def wait_for_yolo(self, timeout=30.0):
        if rospy.is_shutdown():
            return False
            
        rospy.loginfo(f"等待YOLO信号，超时时间: {timeout}秒...")
        
        start_time = rospy.Time.now()
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown():
            if self.yolo_received:
                rospy.loginfo("成功收到YOLO信号")
                return True
            
            elapsed_time = (rospy.Time.now() - start_time).to_sec()
            if elapsed_time >= timeout:
                rospy.logwarn(f"等待YOLO信号超时 ({timeout}秒)")
                return False
            
            if int(elapsed_time) % 5 == 0 and int(elapsed_time) > 0:
                rospy.loginfo(f"已等待 {int(elapsed_time)} 秒，继续等待YOLO信号...")
            
            rate.sleep()
        
        return False
    
    def publish_velocity(self, x, y, duration):
        if rospy.is_shutdown():
            return
            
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
        
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        self.cmd_vel_pub.publish(twist)
        rospy.loginfo("停止运动")
    
    def reach_goal(self, goal_x, goal_y, goal_yaw):
        if rospy.is_shutdown():
            return False
            
        twist = Twist()
        target_x = goal_x
        target_y = goal_y
        
        if abs(target_x - self.current_x) > abs(target_y - self.current_y):
            twist.linear.x = self.speed if target_x > self.current_x else -self.speed
            twist.linear.y = 0.0
            axis = 'x'
        else:
            twist.linear.y = self.speed if target_y > self.current_y else -self.speed
            twist.linear.x = 0.0
            axis = 'y'
        
        rate = rospy.Rate(10)
        
        while not rospy.is_shutdown():
            if axis == 'x':
                distance = abs(target_x - self.current_x)
                rospy.loginfo(f"当前x坐标: {self.current_x:.2f}, 目标x坐标: {goal_x}, 还需移动: {distance:.2f} 米")
                
                if distance < self.tolerance:
                    twist.linear.x = 0.0
                    self.cmd_vel_pub.publish(twist)
                    rospy.loginfo(f"到达目标点 ({goal_x}, {goal_y})，x轴平移完成")
                    break
            
            elif axis == 'y':
                distance = abs(target_y - self.current_y)
                rospy.loginfo(f"当前y坐标: {self.current_y:.2f}, 目标y坐标: {goal_y}, 还需移动: {distance:.2f} 米")
                
                if distance < self.tolerance:
                    twist.linear.y = 0.0
                    self.cmd_vel_pub.publish(twist)
                    rospy.loginfo(f"到达目标点 ({goal_x}, {goal_y})，y轴平移完成")
                    break
            
            self.cmd_vel_pub.publish(twist)
            rate.sleep()
            
            if rospy.is_shutdown():
                twist.linear.x = 0.0
                twist.linear.y = 0.0
                self.cmd_vel_pub.publish(twist)
                return False
        
        if rospy.is_shutdown():
            return False
            
        rospy.loginfo(f"开始旋转到目标yaw ({goal_yaw})")
        
        angle_error = self.current_yaw - goal_yaw
        angle_error = (angle_error + math.pi) % (2 * math.pi) - math.pi
        
        while abs(angle_error) > self.angle_tolerance and not rospy.is_shutdown():
            rospy.loginfo(f"当前yaw: {self.current_yaw:.2f}, 目标yaw: {goal_yaw}, 还需旋转: {angle_error:.2f} 弧度")
            
            twist.angular.z = self.angular_speed if angle_error > 0 else -self.angular_speed
            self.cmd_vel_pub.publish(twist)
            rate.sleep()
            
            angle_error = self.current_yaw - goal_yaw
            angle_error = (angle_error + math.pi) % (2 * math.pi) - math.pi
        
        if rospy.is_shutdown():
            twist.angular.z = 0.0
            self.cmd_vel_pub.publish(twist)
            return False
            
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)
        rospy.loginfo(f"目标yaw调整完成 ({goal_yaw})")
        rospy.sleep(0.5)  # 停止0.5秒
        
        return True
    
    def run(self):
        # 等待start信号
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and not self.start_received:
            rate.sleep()
        
        rospy.loginfo("开始自动导航任务")
        
        # 只导航到前13个点
        for i, (goal_x, goal_y, goal_yaw) in enumerate(self.goals[:13]):
            rospy.loginfo(f"前往目标点 {i+1}/13: ({goal_x}, {goal_y}, {goal_yaw})")
            
            # 设置不同路径段的速度（只对前13个点有效）
            if i == 12:  # 点13到点14的过程（现在不会执行）
                self.speed = 0.3
                rospy.loginfo("设置速度: 0.3 m/s (点13→点14)")
            else:
                self.speed = 0.2  # 默认速度
                rospy.loginfo("设置速度: 0.2 m/s (默认)")
            
            if not self.reach_goal(goal_x, goal_y, goal_yaw):
                rospy.logerr(f"无法到达目标点 {i+1}")
                return
            
            if rospy.is_shutdown():
                break
            
            # 在点2,5,8,11处发布到达信号并等待YOLO信号（只对前13个点有效）
            if i in [1, 4, 7, 10]:  # 对应点2,5,8,11
                rospy.loginfo(f"到达点{i+1}，发布/wheels/arrive信号")
                self.arrive_pub.publish(Int32(1))
                
                # 等待YOLO信号
                if not self.wait_for_yolo(timeout=30.0):
                    rospy.logwarn(f"YOLO信号未收到，继续前往下一个点")
                self.yolo_received = False
        
        # 到达点13后停止，不再继续后续导航
        rospy.loginfo("已到达点13，导航任务完成，停止运动")
        
        # 发布停止指令确保机器人完全停止
        twist = Twist()
        twist.linear.x = 0.0
        twist.linear.y = 0.0
        twist.angular.z = 0.0
        self.cmd_vel_pub.publish(twist)


if __name__ == '__main__':
    try:
        navigator = AdvancedNavigator()
        navigator.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("导航程序被中断")
    except KeyboardInterrupt:
        rospy.loginfo("程序被用户中断")
