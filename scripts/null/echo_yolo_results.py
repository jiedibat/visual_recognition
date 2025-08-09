#!/usr/bin/env python3
import rospy
from visual_recognition.msg import recognition_results

def callback(data):
    # 只在允许的时间点处理数据
    if rospy.Time.now() - last_print_time >= rospy.Duration(2.0):
        rospy.loginfo("Received data (2s throttle): %s", data)
        last_print_time = rospy.Time.now()

rospy.init_node('yolo_results_listener')
last_print_time = rospy.Time.now()
rospy.Subscriber("/yolo/results", recognition_results, callback)
rospy.spin()