#!/usr/bin/env python3
import os
import subprocess
import rospy
from std_msgs.msg import Float32MultiArray
from waiting import wait

def callback(data):
    global dist
    all_dist = data.data
    dist = all_dist[2]

def waitResume(dist):
    if dist <= Range:
        return True
    return False

def waitExceed(dist):
    if dist > Range:
        return True
    return False

if __name__ == '__main__':
    rospy.init_node('three_robot2_3_comm', anonymous=True)
    Range = rospy.get_param("/three_robot2_3_comm/Range")
    dist = 0
    dist_sub = rospy.Subscriber('three_robots_dist', Float32MultiArray, callback, queue_size=1)
    rate = rospy.Rate(10)
    cmd_relay2_3 = ["rosrun", "topic_tools",  "relay", "robot2/map_robot2",  "robot2/map_robot3"]
    cmd_relay3_2 = ["rosrun", "topic_tools",  "relay", "robot3/map_robot3",  "robot3/map_robot2"]

    while not rospy.is_shutdown():
        wait(lambda: waitResume(dist))
        print("Robots 2 and 3 are within comm. range")
        proc_relay2_3 = subprocess.Popen(cmd_relay2_3)
        proc_relay3_2 = subprocess.Popen(cmd_relay3_2)
        wait(lambda: waitExceed(dist))
        print("Robots 2 and 3 are out of comm. range")
        proc_relay2_3.terminate()
        proc_relay3_2.terminate()
    rospy.spin()