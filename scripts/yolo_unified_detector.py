#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
优化YOLOv5 ROS节点：提升识别精度、线程解耦、修复BGR/RGB通道问题
"""
import rospy
import cv2
import numpy as np
import torch
import os
import queue
import threading
from sensor_msgs.msg import Image

class YoloSimpleDetector:
    def __init__(self):
        # 模型参数
        default_model = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                     'yolo', 'weights', 'best.pt')
        self.model_path = rospy.get_param('~model_path', default_model)
        self.yolov5_path = rospy.get_param('~yolov5_path', os.path.expanduser('~/yolov5'))
        self.conf_threshold = rospy.get_param('~conf_threshold', 0.35)
        self.iou_threshold = rospy.get_param('~iou_threshold', 0.45)
        self.img_size = rospy.get_param('~img_size', 640)
        self.device = rospy.get_param('~device', 'cpu')
        self.queue_max_size = rospy.get_param('~queue_max_size', 1)
        self.frame_timeout = rospy.get_param('~frame_timeout', 0.1)

        # 类别名称（和你训练时一致）
        self.class_names = [
            'community_person',
            'non_resident',
            'red_light',
            'yellow_light',
            'green_light',
            'license_plate',
        ]
        self.class_colors = [
            (0, 255, 0),
            (0, 0, 255),
            (0, 0, 255),
            (0, 255, 255),
            (0, 255, 0),
            (255, 0, 255),
        ]

        self.model = None
        self.load_model()

        # 图像队列 + 独立推理线程（解决回调阻塞，丢弃过期帧）
        self.img_queue = queue.Queue(maxsize=self.queue_max_size)
        self.infer_thread = threading.Thread(target=self.infer_loop, daemon=True)
        self.infer_thread.start()

        # 发布器：可视化结果图
        self.img_pub = rospy.Publisher('/yolo/result_image', Image, queue_size=1)
        # 订阅相机图像
        self.image_sub = rospy.Subscriber(
            '/patrol_camera/image_raw', Image, self.image_cb, queue_size=1)
        rospy.loginfo("Optimized YOLO detector ready.")

    def load_model(self):
        """加载训练好的YOLOv5模型"""
        try:
            self.model = torch.hub.load(
                self.yolov5_path, 'custom',
                path=self.model_path,
                source='local',
                device=self.device,
                verbose=False
            )
            self.model.conf = self.conf_threshold
            self.model.iou = self.iou_threshold
            # 开启半精度加速（cuda下生效，不影响cpu）
            if "cuda" in self.device:
                self.model.half()
            rospy.loginfo("YOLOv5 loaded successfully")
        except Exception as e:
            rospy.logerr("Load model failed: %s", str(e))
            self.model = None

    def image_cb(self, msg):
        """图像订阅回调：只压入队列，不做推理，减轻回调压力"""
        # 校验图像编码
        if msg.encoding not in ["bgr8", "rgb8"]:
            rospy.logwarn(f"Unsupported image encoding {msg.encoding}, skip")
            return
        # 队列满时丢弃旧帧，只保留最新图像
        try:
            self.img_queue.put_nowait((msg, rospy.Time.now()))
        except queue.Full:
            try:
                self.img_queue.get_nowait()
                self.img_queue.put_nowait((msg, rospy.Time.now()))
            except:
                pass

    def infer_loop(self):
        """独立推理循环"""
        rate = rospy.Rate(100)
        while not rospy.is_shutdown():
            try:
                msg, stamp = self.img_queue.get(timeout=0.1)
            except queue.Empty:
                rate.sleep()
                continue

            # 丢弃超时帧
            now = rospy.Time.now()
            if (now - stamp).to_sec() > self.frame_timeout:
                rospy.logdebug("Drop expired frame")
                continue

                        # ROS图像转OpenCV
            try:
                img_array = np.frombuffer(msg.data, dtype=np.uint8)
                frame = img_array.reshape(msg.height, msg.width, 3)
            except Exception as e:
                rospy.logerr("Image convert error: %s", e)
                continue

            if self.model is None:
                self.publish_image(frame, msg.header)
                continue

            # 根据图片编码决定是否转换色彩通道
            if msg.encoding == "rgb8":
                frame_rgb = frame
            else: # bgr8
                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                
            results = self.model(frame_rgb, size=self.img_size)

            pred = results.pred[0].cpu().numpy()
            vis_img = frame.copy()

            # 绘制检测框，增加边界裁剪，防止框超出画面
            h_img, w_img = frame.shape[:2]
            for det in pred:
                x1, y1, x2, y2, conf, cls = det
                cls_id = int(cls)
                if cls_id >= len(self.class_names):
                    continue
                # 裁剪坐标到图片边界
                x1 = max(0, int(x1))
                y1 = max(0, int(y1))
                x2 = min(w_img - 1, int(x2))
                y2 = min(h_img - 1, int(y2))
                if x1 >= x2 or y1 >= y2:
                    continue

                label = f"{self.class_names[cls_id]} {conf:.2f}"
                color = self.class_colors[cls_id]
                cv2.rectangle(vis_img, (x1, y1), (x2, y2), color, 2)
                cv2.putText(vis_img, label, (x1, max(10, y1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)

            # 发布可视化图像
            self.publish_image(vis_img, msg.header)

    def publish_image(self, cv_img, header):
        """OpenCV图像转ROS Image消息并发布"""
        img_msg = Image()
        img_msg.header = header
        img_msg.height = cv_img.shape[0]
        img_msg.width = cv_img.shape[1]
        img_msg.encoding = "bgr8"
        img_msg.is_bigendian = 0
        img_msg.step = cv_img.shape[1] * 3
        img_msg.data = cv_img.tobytes()
        self.img_pub.publish(img_msg)

if __name__ == '__main__':
    rospy.init_node('yolo_detector', anonymous=True)
    try:
        detector = YoloSimpleDetector()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass

