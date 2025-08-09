#!/usr/bin/env python3
# /home/lyh/anaconda3/envs/pytorch1.6/bin/python3.8

import torch
import numpy as np
import os
import cv2 as cv
import rospy
from arm_controller.msg import control
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from visual_recognition.srv import TriggerRecognition, TriggerRecognitionResponse
from visual_recognition.msg import yolo_results, recognition_results

class Visual_recognition():
    def __init__(self):
        rospy.init_node('visual_recognition')
        # 获取yolo目录路径
        yolo_path = rospy.get_param('~yolov_path', '')
        # 获取权重文件位置
        weight_path = rospy.get_param('~weight_path', '')
        # 获取置信度参数
        conf = rospy.get_param('~conf', '')

        
        # 初始化模型
        self.model = torch.hub.load(yolo_path, 'custom', path=weight_path, source='local')
        self.model.conf = conf
        # 设置随机颜色区分目标
        self.color = [list(np.random.choice(range(256), size=3)) for i in range(len(self.model.names))]

        # 初始化订阅节点 /usb_cam/image_raw是实体的相机图像话题
        rospy.Subscriber('/hand_camera/image_raw',Image,self.image_callback)

        # 初始化 CvBridge
        # self.bridge = CvBridge() 
        # 初始化服务（用于触发单次识别，并发布结果话题） 发布服务： 服务名             服务信息                   回调函数
        # self.recognition_service = rospy.Service('trigger_recognition', TriggerRecognition, self.trigger_recognition_callback)

        # 初始化发布节点（定义发布者）
        self.pub_image = rospy.Publisher('/yolo/image', Image, queue_size=10)
        self.pub_data = rospy.Publisher('/yolo/results', recognition_results, queue_size=10)
        
        self.image_pub = Image()

    
    #获取画面帧，并制作锚框，发布带有锚框的结果图像
    def image_callback(self,frame):

        # rospy.loginfo("Image received!")  # 检查是否回调到此
        bridgr = CvBridge()
        # 将消息转为rgb uint8
        img = bridgr.imgmsg_to_cv2(frame,'rgb8')
        # 预测结果(输入图像格式为rgb)
        results = self.model(img)


        detections = results.pandas().xyxy[0].values
        # 只在有检测结果时输出日志（每3秒最多提示一次）
        if len(detections) > 0:
            if not hasattr(self, '_last_log_time') or (rospy.Time.now() - self._last_log_time).to_sec() >= 3.0:
                rospy.loginfo("YOLO raw results: %s", detections)
                self._last_log_time = rospy.Time.now()
        #rospy.loginfo("YOLO raw results: %s", results.pandas().xyxy[0].values)  # 输出原始检测结果  改不为空输出

        # 绘制框图，并发布图像    
        img = self.box_selection(results.pandas().xyxy[0].values, img)
        image_pub = Image()
        # 颜色空间转换 
        image_pub = bridgr.cv2_to_imgmsg(img, 'bgr8')
        # 发布带有结果的图像（发布者发布）
        self.pub_image.publish(image_pub)


    # def trigger_recognition_callback(self, req):
    #     """服务回调函数：触发单次识别"""
    #     try:
    #         rospy.loginfo("Image received!")  # 检查是否回调到此
    #         # bridgr = CvBridge()
    #         # 获取一帧图像
    #         frame = rospy.wait_for_message('/hand_camera/image_raw', Image, timeout=5.0)
    #         img = self.bridge.imgmsg_to_cv2(frame, 'rgb8')
            
    #         # YOLO识别预测结果
    #         results = self.model(img)
    #         rospy.loginfo("YOLO raw results: %s", results.pandas().xyxy[0].values)  # 输出原始检测结果  

    #         # 发布结果
    #         img = self.box_selection(results.pandas().xyxy[0].values, img)  #box_selection函数发布results
    #         image_pub = self.bridge.cv2_to_imgmsg(img, 'bgr8')
    #         self.pub_image.publish(image_pub)
    #         return TriggerRecognitionResponse(success=True)
    #     except Exception as e:
    #         rospy.logerr(f"yolo Recognition failed: {e}")
    #         return TriggerRecognitionResponse(success=False)
        

    #获得结果信息坐标以及置信度，画出结果框，发布结果文字信息
    def box_selection(self, datas, image):
        #图片锚框信息，图片
        # 转换为opencv图像格式bgr
        image = cv.cvtColor(image, cv.COLOR_RGB2BGR)
        pub_yolo_data = recognition_results()
        pub_yolo_data = []
        # 遍历数据
        for data in datas:
            # 发布数据
            yolo_data = yolo_results()
            yolo_data.class_id = data[-2]
            yolo_data.class_name = data[-1]
            yolo_data.xmin = data[0]
            yolo_data.ymin = data[1]
            yolo_data.xmax = data[2]
            yolo_data.ymax = data[3]
            yolo_data.conf = data[-3]
            pub_yolo_data.append(yolo_data)

            color = self.color[data[-2]]

            # 绘制选择框
            cv.rectangle(image,(int(data[0]),int(data[1]-3)),
                         (int(data[2]),int(data[3])),
                         (int(color[0]), int(color[1]), int(color[2])),
                         4)
            # 显示类别名
            cv.putText(image, data[-1],
                       (int(data[0]),int(data[1]) - 6),
                       cv.FONT_HERSHEY_SIMPLEX,0.6,(int(color[0]), int(color[1]), int(color[2])),1,cv.LINE_AA)
            # 绘制概率
            cv.putText(image, str(int(data[-3]*100)/100),
                       (int(data[0]),int(data[3])),
                       cv.FONT_HERSHEY_SIMPLEX,0.6, (int(color[0]), int(color[1]), int(color[2])),1,cv.LINE_AA)
            
            cv.circle(image, (int(data[0]+(data[2]-data[0])/2),int(data[1]+(data[3]-data[1])/2)), 2, (int(color[0]), int(color[1]), int(color[2])), 2)
        # 发布带有结果文字信息（发布者发布） 
        self.pub_data.publish(pub_yolo_data)

        return image
        

if __name__ == "__main__":
    vr = Visual_recognition()
    rospy.spin()
