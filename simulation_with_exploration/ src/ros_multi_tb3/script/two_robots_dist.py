#!/usr/bin/env python3
import sys
import os
import math
import subprocess
from gazebo_msgs.srv import GetModelState
import rospy
from std_msgs.msg import Float32, Float32MultiArray

def Dist(u, v):
    return math.sqrt((u[0] - v[0])**2 + (u[1] - v[1])**2)

def robot1_xy_callback(data):
    global robot1_xy
    robot1_xy = data.data

def robot2_xy_callback(data):
    global robot2_xy
    robot2_xy = data.data

# def RobotDist():
#     try:
#         model_coordinates = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
#     except:
#         rate.sleep()
#     robot1_coord = model_coordinates('turtlebot3robot1', '')
#     robot2_coord = model_coordinates('turtlebot3robot2', '')
#     robot1_pos = (round(robot1_coord.pose.position.x, 2), round(robot1_coord.pose.position.y, 2))
#     robot2_pos = (round(robot2_coord.pose.position.x, 2), round(robot2_coord.pose.position.y, 2))
#     # robot1_pos_str = '-x ' + str(robot1_pos[0]) + ' -y ' + str(robot1_pos[1]) + ' -z 0.0 -Y 1.57'
#     # robot2_pos_str = '-x ' + str(robot2_pos[0]) + ' -y ' + str(robot2_pos[1]) + ' -z 0.0 -Y 1.57'
    
#     # robot1_pos_pub.publish(robot1_pos_str)
#     # robot2_pos_pub.publish(robot2_pos_str)
#     dist_pub.publish(Dist(robot1_pos, robot2_pos))

def RobotDist():
    dist_pub.publish(round(Dist(robot1_xy, robot2_xy),2))

if __name__ == '__main__':
    rospy.init_node('two_robots_dist', anonymous=True)
    rospy.Subscriber('robot1/robot_pos', Float32MultiArray, robot1_xy_callback, queue_size=1)
    rospy.Subscriber('robot2/robot_pos', Float32MultiArray, robot2_xy_callback, queue_size=1)
    dist_pub = rospy.Publisher('two_robots_dist', Float32, queue_size=1)
    cmd_kill = ["pkill", "-9", "-f", "two_robots_comm.py"]
    # cmd_pb_robot1 = ["rosservice", "call", "/robot1/write_state", "'" + os.path.expanduser('~') + "/MWFCN_catkin/src/sim_env/saved_maps/robot1.pbstream'" , "true"]
    # cmd_pb_robot2 = ["rosservice", "call", "/robot2/write_state", "'" + os.path.expanduser('~') + "/MWFCN_catkin/src/sim_env/saved_maps/robot2.pbstream'" , "true"]
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        try:
            rospy.sleep(1)
            RobotDist()
        except KeyboardInterrupt:
            print('Interrupted')
            # proc_pb_robot1 = subprocess.Popen(cmd_pb_robot1)
            # proc_pb_robot2 = subprocess.Popen(cmd_pb_robot2)
            # rospy.sleep(3)
            proc_kill = subprocess.Popen(cmd_kill)
            try:
                sys.exit(130)
            except SystemExit:
                os._exit(130)
    rospy.spin()