#!/usr/bin/env python3
import os
import subprocess
import rospy
from std_msgs.msg import Float32MultiArray
from waiting import wait

def callback(data):
    global dist
    all_dist = data.data
    dist = all_dist[8]

def waitResume(dist):
    if dist <= Range:
        return True
    return False

def waitExceed(dist):
    if dist > Range:
        return True
    return False

if __name__ == '__main__':
    rospy.init_node('five_robot3_5_comm', anonymous=True)
    Range = rospy.get_param("/five_robot3_5_comm/Range")
    dist = 0
    dist_sub = rospy.Subscriber('five_robots_dist', Float32MultiArray, callback, queue_size=1)
    rate = rospy.Rate(10)
    cmd_relay3_5 = ["rosrun", "topic_tools",  "relay", "robot3/map_robot3",  "robot3/map_robot5"]
    cmd_relay5_3 = ["rosrun", "topic_tools",  "relay", "robot5/map_robot5",  "robot5/map_robot3"]

    while not rospy.is_shutdown():
        wait(lambda: waitResume(dist))
        print("Robots 3 and 5 are within comm. range")
        proc_relay3_5 = subprocess.Popen(cmd_relay3_5)
        proc_relay5_3 = subprocess.Popen(cmd_relay5_3)
        wait(lambda: waitExceed(dist))
        print("Robots 3 and 5 are out of comm. range")
        proc_relay3_5.terminate()
        proc_relay5_3.terminate()
    rospy.spin()