#!/usr/bin/env python3
import sys
import os
import math
import subprocess
from gazebo_msgs.srv import GetModelState
import rospy
from std_msgs.msg import Float32MultiArray

def Dist(u, v):
    return math.sqrt((u[0] - v[0])**2 + (u[1] - v[1])**2)

def robot1_xy_callback(data):
    global robot1_xy
    robot1_xy = data.data

def robot2_xy_callback(data):
    global robot2_xy
    robot2_xy = data.data

def robot3_xy_callback(data):
    global robot3_xy
    robot3_xy = data.data

def robot4_xy_callback(data):
    global robot4_xy
    robot4_xy = data.data

def robot5_xy_callback(data):
    global robot5_xy
    robot5_xy = data.data

def RobotDist():
    dist_pub_msg = Float32MultiArray()
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot2_xy),2))
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot3_xy),2))
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot4_xy),2))
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot5_xy),2))
    dist_pub_msg.data.append(round(Dist(robot2_xy, robot3_xy),2))
    dist_pub_msg.data.append(round(Dist(robot2_xy, robot4_xy),2))
    dist_pub_msg.data.append(round(Dist(robot2_xy, robot5_xy),2))
    dist_pub_msg.data.append(round(Dist(robot3_xy, robot4_xy),2))
    dist_pub_msg.data.append(round(Dist(robot3_xy, robot5_xy),2))
    dist_pub_msg.data.append(round(Dist(robot4_xy, robot5_xy),2))
    dist_pub.publish(dist_pub_msg)

if __name__ == '__main__':
    rospy.init_node('four_robots_dist', anonymous=True)
    rospy.Subscriber('robot1/robot_pos', Float32MultiArray, robot1_xy_callback, queue_size=1)
    rospy.Subscriber('robot2/robot_pos', Float32MultiArray, robot2_xy_callback, queue_size=1)
    rospy.Subscriber('robot3/robot_pos', Float32MultiArray, robot3_xy_callback, queue_size=1)
    rospy.Subscriber('robot4/robot_pos', Float32MultiArray, robot4_xy_callback, queue_size=1)
    rospy.Subscriber('robot5/robot_pos', Float32MultiArray, robot5_xy_callback, queue_size=1)
    dist_pub = rospy.Publisher('five_robots_dist', Float32MultiArray, queue_size=1)
    cmd_kill_1 = ["pkill", "-9", "-f", "robot1_2_comm.py"]
    cmd_kill_2 = ["pkill", "-9", "-f", "robot1_3_comm.py"]
    cmd_kill_3 = ["pkill", "-9", "-f", "robot1_4_comm.py"]
    cmd_kill_4 = ["pkill", "-9", "-f", "robot1_5_comm.py"]
    cmd_kill_5 = ["pkill", "-9", "-f", "robot2_3_comm.py"]
    cmd_kill_6 = ["pkill", "-9", "-f", "robot2_4_comm.py"]
    cmd_kill_7 = ["pkill", "-9", "-f", "robot2_5_comm.py"]
    cmd_kill_8 = ["pkill", "-9", "-f", "robot3_4_comm.py"]
    cmd_kill_9 = ["pkill", "-9", "-f", "robot3_5_comm.py"]
    cmd_kill_10 = ["pkill", "-9", "-f", "robot4_5_comm.py"]
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        try:
            rospy.sleep(1)
            RobotDist()
        except KeyboardInterrupt:
            print('Interrupted')
            proc_kill_1 = subprocess.Popen(cmd_kill_1)
            proc_kill_2 = subprocess.Popen(cmd_kill_2)
            proc_kill_3 = subprocess.Popen(cmd_kill_3)
            proc_kill_4 = subprocess.Popen(cmd_kill_4)
            proc_kill_5 = subprocess.Popen(cmd_kill_5)
            proc_kill_6 = subprocess.Popen(cmd_kill_6)
            proc_kill_7 = subprocess.Popen(cmd_kill_7)
            proc_kill_8 = subprocess.Popen(cmd_kill_8)
            proc_kill_9 = subprocess.Popen(cmd_kill_9)
            proc_kill_10 = subprocess.Popen(cmd_kill_10)
            try:
                sys.exit(130)
            except SystemExit:
                os._exit(130)
    rospy.spin()