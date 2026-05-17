#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rospy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import torch
import cv2
import json

class FruitDetectionNode:
    def __init__(self):
        rospy.init_node('fruit_detection_node', anonymous=True)

        self.pub = rospy.Publisher('/camera/detections', String, queue_size=10)  
        self.bridge = CvBridge()

        # 加载YOLOv5模型（建议提前放在ROS包内）
        self.model = torch.hub.load('ultralytics/yolov5', 'custom', path='/home/user/best.pt')
        self.model.conf = 0.5

        rospy.Subscriber('/camera/color/image_raw', Image, self.image_callback)

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        results = self.model(cv_image)

        detections = []
        for *xyxy, conf, cls in results.xyxy[0]:
            x1, y1, x2, y2 = map(float, xyxy)
            detections.append({
                'bbox': [x1, y1, x2, y2],
                'confidence': float(conf),
                'class_id': int(cls),
                'class_name': self.model.names[int(cls)]
            })

        # 发布JSON格式检测结果
        self.pub.publish(json.dumps(detections))

if __name__ == '__main__':
    try:
        FruitDetectionNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
