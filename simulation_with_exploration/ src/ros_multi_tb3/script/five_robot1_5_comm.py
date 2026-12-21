#!/usr/bin/env python3
import os
import subprocess
import rospy
from std_msgs.msg import Float32MultiArray
from waiting import wait

def callback(data):
    global dist
    all_dist = data.data
    dist = all_dist[3]

def waitResume(dist):
    if dist <= Range:
        return True
    return False

def waitExceed(dist):
    if dist > Range:
        return True
    return False

if __name__ == '__main__':
    rospy.init_node('five_robot1_5_comm', anonymous=True)
    Range = rospy.get_param("/five_robot1_5_comm/Range")
    dist = 0
    dist_sub = rospy.Subscriber('five_robots_dist', Float32MultiArray, callback, queue_size=1)
    rate = rospy.Rate(10)
    cmd_relay1_5 = ["rosrun", "topic_tools",  "relay", "robot1/map_robot1",  "robot1/map_robot5"]
    cmd_relay5_1 = ["rosrun", "topic_tools",  "relay", "robot5/map_robot5",  "robot5/map_robot1"]

    while not rospy.is_shutdown():
        wait(lambda: waitResume(dist))
        print("Robots 1 and 5 are within comm. range")
        proc_relay1_5 = subprocess.Popen(cmd_relay1_5)
        proc_relay5_1 = subprocess.Popen(cmd_relay5_1)
        wait(lambda: waitExceed(dist))
        print("Robots 1 and 5 are out of comm. range")
        proc_relay1_5.terminate()
        proc_relay5_1.terminate()
    rospy.spin()