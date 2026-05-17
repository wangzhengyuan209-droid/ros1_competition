#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
完整 ROS1 节点：rknn_apple_node.py
适配 4 层 int8-NCHW 输出的 YOLOv5-rknn 模型
"""

import rospy
import numpy as np
import cv2
import os
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_msgs.msg import String
import json

try:
    from rknnlite.api import RKNNLite
except ImportError as e:
    rospy.logfatal("RKNNLite 未安装：pip3 install rknn_toolkit_lite2")
    exit(1)

# --------------- 配置 ---------------
NODE_NAME   = "rknn_apple_node"
MODEL_PATH  = os.path.join(os.path.dirname(__file__), "../models/best.rknn")
INPUT_SIZE  = 640
CLASSES     = ['Red_apple', 'Green_apple']
CONF_THRES  = 0.50
NMS_THRES   = 0.45
CLASS_COLOR = {'Red_apple': (0, 0, 255), 'Green_apple': (0, 255, 0)}

# YOLOv5 anchor（每尺度 3 组，共 9 组）
ANCHORS = np.array([
    [[10, 13], [16, 30], [33, 23]],       # 80×80
    [[30, 61], [62, 45], [59, 119]],      # 40×40
    [[116, 90], [156, 198], [373, 326]]   # 20×20]
], dtype=np.float32)

STRIDES = np.array([8, 16, 32])

# --------------- 工具 ---------------
def sigmoid(x):
    return 1 / (1 + np.exp(-x))

class RKNNAppleNode:
    def __init__(self):
        rospy.init_node(NODE_NAME, anonymous=True)

        # 1. 加载 & 初始化 RKNN
        self.rknn = RKNNLite()
        ret = self.rknn.load_rknn(MODEL_PATH)
        if ret != 0:
            rospy.signal_shutdown("RKNN 模型加载失败")
        ret = self.rknn.init_runtime()
        if ret != 0:
            rospy.signal_shutdown("RKNN runtime 初始化失败")
        rospy.loginfo("RKNN 模型加载成功")

        # 2. ROS 通信
        self.bridge = CvBridge()
        self.json_pub = rospy.Publisher("/camera/detections", String, queue_size=10)
        rospy.Subscriber("/camera/color/image_raw", Image,
                 self.img_cb, queue_size=1, buff_size=2**24)

    # ---------- 前处理 ----------
    def letterbox(self, im, new_shape=INPUT_SIZE, stride=32):
        shape = im.shape[:2]
        if isinstance(new_shape, int):
            new_shape = (new_shape, new_shape)
        r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
        new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
        dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
        dw, dh = dw % stride, dh % stride
        dw /= 2; dh /= 2
        im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
        top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
        left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
        im = cv2.copyMakeBorder(im, top, bottom, left, right,
                                cv2.BORDER_CONSTANT, value=(114, 114, 114))
        return im, r, (dw, dh)

    # ---------- 后处理 ----------
    def postprocess(self, outs, img_h, img_w, ratio, pad):
        """把 4 层输出解码成 (N,7)"""
        boxes, scores, cls_ids = [], [], []

        # 逐层解码
        for i, pred in enumerate(outs):
            pred = pred.astype(np.float32)          # int8 → float
            bs, na, ny, nx, nc = pred.shape         # [1,3,ny,nx,7]
            pred = pred.reshape(na * ny * nx, nc)   # [na*ny*nx,7]

            grid_x, grid_y = np.meshgrid(np.arange(nx), np.arange(ny))
            anchor = ANCHORS[i]

            # 反算绝对坐标
            pred[..., 0] = (sigmoid(pred[..., 0]) * 2 - 0.5 + grid_x.reshape(-1)) * STRIDES[i]
            pred[..., 1] = (sigmoid(pred[..., 1]) * 2 - 0.5 + grid_y.reshape(-1)) * STRIDES[i]
            pred[..., 2] = (sigmoid(pred[..., 2]) * 2) ** 2 * anchor[:, 0]
            pred[..., 3] = (sigmoid(pred[..., 3]) * 2) ** 2 * anchor[:, 1]

            conf = sigmoid(pred[..., 4])
            cls  = sigmoid(pred[..., 5:])

            # 过滤低置信度
            obj_mask = conf > CONF_THRES
            if not np.any(obj_mask):
                continue
            pred = pred[obj_mask]
            conf = conf[obj_mask]
            cls  = cls[obj_mask]

            # 类别置信度 = obj_conf * cls_conf
            cls_score = conf * np.max(cls, axis=1)
            cls_id    = np.argmax(cls, axis=1)

            # 转左上角 + 宽高
            x, y, w, h = pred[:, 0], pred[:, 1], pred[:, 2], pred[:, 3]
            x1 = (x - w / 2 - pad[0]) / ratio
            y1 = (y - h / 2 - pad[1]) / ratio
            x2 = (x + w / 2 - pad[0]) / ratio
            y2 = (y + h / 2 - pad[1]) / ratio

            # 收集
            for j in range(len(x1)):
                boxes.append([int(x1[j]), int(y1[j]), int(x2[j] - x1[j]), int(y2[j] - y1[j])])
                scores.append(float(cls_score[j]))
                cls_ids.append(int(cls_id[j]))

        # NMS
        idxs = cv2.dnn.NMSBoxes(boxes, scores, CONF_THRES, NMS_THRES)
        idxs = idxs.flatten() if len(idxs) else []
        return [(boxes[i], scores[i], cls_ids[i]) for i in idxs]

    # ---------- 主回调 ----------
    def img_cb(self, ros_img):
        try:
            im0 = self.bridge.imgmsg_to_cv2(ros_img, "bgr8")
        except Exception as e:
            rospy.logerr(e)
            return

        img, ratio, (dw, dh) = self.letterbox(im0)
        # NCHW int8
        blob = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        blob = np.transpose(blob, (2, 0, 1))  # HWC → CHW
        blob = np.expand_dims(blob, 0)        # 1×3×640×640
        blob = blob.astype(np.int8)

        outs = self.rknn.inference([blob])    # 4 outputs
        dets = self.postprocess(outs, im0.shape[0], im0.shape[1], ratio, (dw, dh))

        json_list = []
        for (x, y, w, h), conf, cls_id in dets:
            json_list.append({
                "bbox": [float(x), float(y), float(x + w), float(y + h)],
                "confidence": float(conf),
                "class_id": int(cls_id),
                "class_name": CLASSES[cls_id]
            })

        self.json_pub.publish(String(json.dumps(json_list)))

        # （可选）本地可视化保留
        for (x, y, w, h), conf, cls_id in dets:
            label = CLASSES[cls_id]
            cv2.rectangle(im0, (x, y), (x + w, y + h), CLASS_COLOR[label], 2)
            cv2.putText(im0, f"{label}:{conf:.2f}", (x, y - 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, CLASS_COLOR[label], 2)

        cv2.imshow("RKNN Apple", im0)
        cv2.waitKey(1)

    def on_shutdown(self):
        self.rknn.release()

# --------------- 入口 ---------------
if __name__ == '__main__':
    try:
        node = RKNNAppleNode()
        rospy.on_shutdown(node.on_shutdown)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass