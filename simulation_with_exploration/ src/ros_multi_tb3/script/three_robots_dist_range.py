#!/usr/bin/env python3
import sys
import os
import math
import subprocess
from gazebo_msgs.srv import GetModelState
import rospy
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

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

def RobotDist():
    dist_pub_msg = Float32MultiArray()
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot2_xy),2))
    dist_pub_msg.data.append(round(Dist(robot1_xy, robot3_xy),2))
    dist_pub_msg.data.append(round(Dist(robot2_xy, robot3_xy),2))
    dist_pub.publish(dist_pub_msg)

def RangeMarker(point, Range, markerArray):
    marker = Marker()
    marker.header.frame_id = "/robot1/map"
    marker.header.stamp = rospy.Time.now()
    marker.type = 2
    marker.id = 0
    marker.scale.x = 2*Range
    marker.scale.y = 2*Range
    marker.scale.z = 1.0
    marker.color.r = 0.0
    marker.color.g = 1.0
    marker.color.b = 1.0
    marker.color.a = 0.2
    marker.pose.position.x = point[0]
    marker.pose.position.y = point[1]
    marker.pose.position.z = 0
    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = 0.0
    marker.pose.orientation.w = 1.0
    markerArray.markers.append(marker)
    return markerArray

def PubMarker(robot_pos, Range):
    markerArray = MarkerArray()
    for i in range(len(robot_pos)):
        markerArray = RangeMarker(robot_pos[i], Range, markerArray)
    id = 0
    for m in markerArray.markers:
        m.id = id
        id += 1
    return markerArray

if __name__ == '__main__':
    rospy.init_node('three_robots_dist', anonymous=True)
    Range = rospy.get_param("/three_robot1_2_comm/Range")
    robot1_marker_pub = rospy.Publisher('robot1/visualization_marker_array', MarkerArray, queue_size=10)
    robot2_marker_pub = rospy.Publisher('robot2/visualization_marker_array', MarkerArray, queue_size=10)
    robot3_marker_pub = rospy.Publisher('robot3/visualization_marker_array', MarkerArray, queue_size=10)
    rospy.Subscriber('robot1/robot_pos', Float32MultiArray, robot1_xy_callback, queue_size=1)
    rospy.Subscriber('robot2/robot_pos', Float32MultiArray, robot2_xy_callback, queue_size=1)
    rospy.Subscriber('robot3/robot_pos', Float32MultiArray, robot3_xy_callback, queue_size=1)
    dist_pub = rospy.Publisher('three_robots_dist', Float32MultiArray, queue_size=1)
    cmd_kill_1 = ["pkill", "-9", "-f", "robot1_2_comm.py"]
    cmd_kill_2 = ["pkill", "-9", "-f", "robot1_3_comm.py"]
    cmd_kill_3 = ["pkill", "-9", "-f", "robot2_3_comm.py"]
    rate = rospy.Rate(10)
    while not rospy.is_shutdown():
        try:
            rospy.sleep(1)
            RobotDist()
            dist = [round(Dist(robot1_xy, robot2_xy),2), round(Dist(robot1_xy, robot3_xy),2), round(Dist(robot2_xy, robot3_xy),2)]
            # robot1
            if (dist[0] <= Range and dist[1] > Range):
                robot_pos = [robot1_xy, robot2_xy]
            if (dist[0] > Range and dist[1] <= Range):
                robot_pos = [robot1_xy, robot2_xy]
            if (dist[0] <= Range and dist[1] <= Range):
                robot_pos = [robot1_xy, robot2_xy, robot1_xy, robot3_xy]
            markerArray = PubMarker(robot_pos, Range)
            robot1_marker_pub.publish(markerArray)
            # robot2
            if (dist[0] <= Range and dist[2] > Range):
                robot_pos = [robot1_xy, robot2_xy]
            if (dist[0] > Range and dist[2] <= Range):
                robot_pos = [robot2_xy, robot3_xy]
            if (dist[0] <= Range and dist[2] <= Range):
                robot_pos = [robot1_xy, robot2_xy, robot2_xy, robot3_xy]
            markerArray = PubMarker(robot_pos, Range)
            robot2_marker_pub.publish(markerArray)
            # robot3
            if (dist[1] <= Range and dist[2] > Range):
                robot_pos = [robot1_xy, robot3_xy]
            if (dist[1] > Range and dist[2] <= Range):
                robot_pos = [robot2_xy, robot3_xy]
            if (dist[1] <= Range and dist[2] <= Range):
                robot_pos = [robot1_xy, robot3_xy, robot2_xy, robot3_xy]
            markerArray = PubMarker(robot_pos, Range)
            robot3_marker_pub.publish(markerArray)
        except KeyboardInterrupt:
            print('Interrupted')
            proc_kill_1 = subprocess.Popen(cmd_kill_1)
            proc_kill_2 = subprocess.Popen(cmd_kill_2)
            proc_kill_3 = subprocess.Popen(cmd_kill_3)
            try:
                sys.exit(130)
            except SystemExit:
                os._exit(130)
    rospy.spin()