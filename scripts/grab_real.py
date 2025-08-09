#!/usr/bin/env python3
# -*- conding:utf-8 -*-
import rospy
import numpy as np
import tf
from geometry_msgs.msg import TransformStamped
from visual_recognition.msg import recognition_results
from sensor_msgs.msg import CameraInfo
from ar_track_alvar_msgs.msg import AlvarMarkers
from visual_recognition.srv import *
from arm_controller.srv import *
from std_srvs.srv import Empty, EmptyRequest,SetBoolRequest,SetBool
from visual_recognition.srv import TriggerRecognition, TriggerRecognitionResponse
class Visual_grab():

    def __init__(self):
        rospy.init_node('grab_node')
        # 目标位置初始化
        self.target_z = 0
        self.target_x = 0
        self.target_y = 0
        self.depth = 0

        # 获取相机内参                       /usb_cam/camera_info是实体的手臂相机内参
        # try:
        rospy.sleep(5)
        cam_info = rospy.wait_for_message('/hand_camera/camera_info', CameraInfo, timeout=5.0)
        self.cam_matrix = cam_info.K

        # 初始化tf，设置tf频率
        self.rate = rospy.Rate(10.0)
        # 设置tf广播器，发送目标检测物块相机坐标
        self.br = tf.TransformBroadcaster()
        #tf监听
        self.listener = tf.TransformListener() 

        # 等待手臂服务可用
        rospy.wait_for_service('goto_position',timeout=5.0)

        rospy.wait_for_service('trigger_recognition', timeout=5.0)  # 等待YOLO识别服务可用（新增）  拍照看
        
        # 创建服务：控制机器人抓取****************************
        rospy.Service('grab', target_grab, self.grab_callback)

        # 订阅yolo识别话题的结果，一有结果就回调
        rospy.Subscriber('yolo/results', recognition_results, self.yolo_callback)

        rospy.loginfo("Grab node initialized.")
        rospy.spin()


    #计算目标物体相对于机械臂基座（robot）的坐标。
    def listener_tf(self,child,parent,time=rospy.Time(0)):
        """监听tf"""
        try:
            # 等待变换
            self.rate.sleep()     
            self.listener.waitForTransform(child, parent, time, rospy.Duration(10.0))
            print(child,'《-----------',parent)
            (trans, rot) = self.listener.lookupTransform(child, parent, time)
            tf_trans = TransformStamped().transform.translation
            tf_trans.x = trans[0]
            tf_trans.y = trans[1]
            tf_trans.z = trans[2]
            tf_rot = TransformStamped().transform.rotation
            tf_rot.x = rot[0]
            tf_rot.y = rot[1]
            tf_rot.z = rot[2]
            tf_rot.w = rot[3]
            return tf_trans,tf_rot
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            print("did not find the  tf "+parent + "and" + child)
            rospy.logerr(f"TF error from {parent} to {child}: {e}")
        raise  # 抛出异常供上层处理

    #服务：控制机器人抓取****************************对照pick_ar.cpp来搞
    def grab_callback(self,req):
        name=req.class_name
        try:
            #     调用YOLO识别服务，                     服务名                       服务消息
            trigger_recognition = rospy.ServiceProxy('trigger_recognition', TriggerRecognition)
            resp = trigger_recognition.call(TriggerRecognitionRequest())
            if not resp.success:
                rospy.logerr("YOLO recognition failed（grab_callback）")
                return target_grabResponse(False)
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to call YOLO recognition service（grab_callback）: {e}")
            return target_grabResponse(False)

        # 等待YOLO结果
        rospy.sleep(1)  # 等待YOLO结果发布

        #定义手臂移动和吸盘开关的客户端
        grab_client = rospy.ServiceProxy('goto_position', move)
        # pump_on_client = rospy.ServiceProxy('swiftpro/on',Empty)  # 开启气泵
        # pump_off_client = rospy.ServiceProxy('swiftpro/off',Empty)  # 关闭气泵
        pick_client = rospy.ServiceProxy('pick',move)  # 开启气泵
        place_client = rospy.ServiceProxy('place',move)  # 关闭气泵

        #1查询目标物体name相对于机械臂Base的坐标,target_frame="Base" ,source_frame=name
        try:
            rospy.loginfo(f"查询前")
            target_pos, tf_q = self.listener_tf("Base", name)  # 只查询一次
            rospy.loginfo(f"查询结束")
        except Exception as e:
            rospy.logerr(f"TF lookup failed: {e}")
            return target_grabResponse(False)

        #target_pos,tf_q = self.listener_tf("/robot",name)  #/robot

        #2移动机械臂到目标位置, 抓取
        #先去上方定位
        grab_msg = moveRequest()
        grab_msg.pose.position.x = target_pos.x*1000
        grab_msg.pose.position.y = target_pos.y*1000
        grab_msg.pose.position.z = target_pos.z*1000+30
        grab_client.call(grab_msg)
        rospy.sleep(0.5)

        #去抓的位置
        grab_msg = moveRequest()
        grab_msg.pose.position.x = target_pos.x*1000
        grab_msg.pose.position.y = target_pos.y*1000
        grab_msg.pose.position.z = target_pos.z*1000+8
        print(grab_msg)      
        
        
        try:
            pick_client.call(grab_msg)
        except rospy.ServiceException as e:
            rospy.logerr(f"Failed to turn on pump and goto target: {e}")
            return target_grabResponse(False)
        rospy.sleep(0.5)

        #回到物块上方恢复手臂
        grab_msg = moveRequest()
        grab_msg.pose.position.x = target_pos.x*1000
        grab_msg.pose.position.y = target_pos.y*1000
        grab_msg.pose.position.z = target_pos.z*1000+30
        grab_client.call(grab_msg)
        rospy.sleep(0.8)

        #3 去到放下位置的上方
        grab_msg = moveRequest()
        grab_msg.pose.position.x = req.pose.position.x
        grab_msg.pose.position.y = req.pose.position.y
        grab_msg.pose.position.z = req.pose.position.z+40
        grab_client.call(grab_msg) 

        rospy.sleep(0.5)

        #4 去到目标放置位置，准备松开吸盘
        grab_msg = moveRequest()
        grab_msg.pose.position.x = req.pose.position.x
        grab_msg.pose.position.y = req.pose.position.y
        grab_msg.pose.position.z = req.pose.position.z+10
        goto_result = place_client.call(grab_msg)

        # 位置无法到达
        if not goto_result.success:
            #pump_off_client.call(EmptyRequest())
             return target_grabResponse(False)
        # pump_off_client.call(EmptyRequest())
        return target_grabResponse(True)


    def get_depth(self):
        """获取深度"""                                    #/ar_pose_marker
        markers_pose = rospy.wait_for_message('/hand_cam/ar_pose_marker', AlvarMarkers)
        for marker in markers_pose.markers:
            if marker.id == 100:            #中间的ar码100？？？
                self.depth = marker.pose.pose.position.z
                return True


    def yolo_callback(self, yolo_results):
        while not rospy.is_shutdown():  # 持续发布
            for result in yolo_results.results:
                rospy.loginfo(f"进入yolo_callback")
                # 计算目标位置（原逻辑）
                x_min = result.xmin
                y_min = result.ymin
                x_max = result.xmax
                y_max = result.ymax
                center_x = x_min + (x_max - x_min) / 2
                center_y = y_min + (y_max - y_min) / 2
                self.get_depth()
                K = np.array(self.cam_matrix).reshape(3, 3)
                K_inv = np.linalg.inv(K)
                target = K_inv.dot(np.array([center_x, center_y, 1.])).dot(self.depth)
                self.target_x = target[0]
                self.target_y = target[1]
                self.target_z = target[2]
                
                # 发布TF（原逻辑）
                self.br.sendTransform(
                    (self.target_x, self.target_y, self.target_z),
                    tf.transformations.quaternion_from_euler(0, 0, 0),
                    rospy.Time.now(),
                    result.class_name,  # 子坐标系名称（如 "rotor"）
                    'hand_cam_link'  # 父坐标系
                )
                rospy.loginfo(f"发布TF: {result.class_name} -> hand_camera_link")
            rospy.loginfo(f"等待！！！！！！！！！！！！！！！！！！！！！")
            self.rate.sleep()  # 按10Hz频率控制循环
            


if __name__ == "__main__":
    vg = Visual_grab()
