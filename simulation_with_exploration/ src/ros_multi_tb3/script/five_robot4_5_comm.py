#!/usr/bin/env python3
import os
import subprocess
import rospy
from std_msgs.msg import Float32MultiArray
from waiting import wait

def callback(data):
    global dist
    all_dist = data.data
    dist = all_dist[9]

def waitResume(dist):
    if dist <= Range:
        return True
    return False

def waitExceed(dist):
    if dist > Range:
        return True
    return False

if __name__ == '__main__':
    rospy.init_node('five_robot4_5_comm', anonymous=True)
    Range = rospy.get_param("/five_robot4_5_comm/Range")
    dist = 0
    dist_sub = rospy.Subscriber('five_robots_dist', Float32MultiArray, callback, queue_size=1)
    rate = rospy.Rate(10)
    cmd_relay4_5 = ["rosrun", "topic_tools",  "relay", "robot4/map_robot4",  "robot4/map_robot5"]
    cmd_relay5_4 = ["rosrun", "topic_tools",  "relay", "robot5/map_robot5",  "robot5/map_robot4"]

    while not rospy.is_shutdown():
        wait(lambda: waitResume(dist))
        print("Robots 4 and 5 are within comm. range")
        proc_relay4_5 = subprocess.Popen(cmd_relay4_5)
        proc_relay5_4 = subprocess.Popen(cmd_relay5_4)
        wait(lambda: waitExceed(dist))
        print("Robots 4 and 5 are out of comm. range")
        proc_relay4_5.terminate()
        proc_relay5_4.terminate()
    rospy.spin()