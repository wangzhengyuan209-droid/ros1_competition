#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge

class CameraNode:
    def __init__(self):
        rospy.init_node('camera_node', anonymous=True)

        self.rgb_pub = rospy.Publisher('/camera/color/image_raw', Image, queue_size=10)
        self.depth_pub = rospy.Publisher('/camera/depth/image_raw', Image, queue_size=10)

        self.bridge = CvBridge()

        # 打开深度相机（0 表示默认摄像头，实际用深度相机驱动时替换为订阅）
        self.cap = cv2.VideoCapture(0)

        rate = rospy.Rate(30)  # 30fps
        while not rospy.is_shutdown():
            ret, frame = self.cap.read()
            if not ret:
                rospy.logwarn("无法读取相机图像")
                continue

            # 发布RGB图像
            rgb_msg = self.bridge.cv2_to_imgmsg(frame, "bgr8")
            self.rgb_pub.publish(rgb_msg)

            # 模拟深度图（实际应从深度相机获取）
            depth_image = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            depth_msg = self.bridge.cv2_to_imgmsg(depth_image, "mono8")
            self.depth_pub.publish(depth_msg)

            rate.sleep()

if __name__ == '__main__':
    try:
        CameraNode()
    except rospy.ROSInterruptException:
        pass
