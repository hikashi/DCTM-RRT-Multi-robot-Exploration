#!/usr/bin/env python3
import os
import math
import rospy
from std_msgs.msg import Float32MultiArray
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

def Dist(u, v):
    return math.sqrt((u[0] - v[0])**2 + (u[1] - v[1])**2)

def dist_callback(data):
    global dist
    dist = data.data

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

def RobotMarker(point, robot, Range, red, green, markerArray):
    marker = Marker()
    marker.header.frame_id = "/" + robot + "/map"
    marker.header.stamp = rospy.Time.now()
    marker.type = 2
    marker.id = 0
    marker.scale.x = 2*Range
    marker.scale.y = 2*Range
    marker.scale.z = 1.0
    marker.color.r = red
    marker.color.g = green
    marker.color.b = 0.0
    marker.color.a = 0.1
    marker.pose.position.x = point[0]
    marker.pose.position.y = point[1]
    marker.pose.position.z = 0
    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = 0.0
    marker.pose.orientation.w = 1.0
    markerArray.markers.append(marker)
    return markerArray

def PubMarker(point, robot, Range, red, green):
    markerArray = MarkerArray()
    for i in range(len(point)):
        markerArray = RobotMarker(point, robot, Range, red, green, markerArray)
    id = 0
    for m in markerArray.markers:
        m.id = id
        id += 1
    return markerArray

if __name__ == '__main__':
    rospy.init_node('four_robot4_ranges', anonymous=True)
    Range = rospy.get_param("/four_robot1_2_comm/Range")
    rospy.Subscriber('robot1/robot_pos', Float32MultiArray, robot1_xy_callback, queue_size=1)
    rospy.Subscriber('robot2/robot_pos', Float32MultiArray, robot2_xy_callback, queue_size=1)
    rospy.Subscriber('robot3/robot_pos', Float32MultiArray, robot3_xy_callback, queue_size=1)
    rospy.Subscriber('robot4/robot_pos', Float32MultiArray, robot4_xy_callback, queue_size=1)
    rospy.sleep(1)

    dist = [round(Dist(robot1_xy, robot2_xy),2), round(Dist(robot1_xy, robot3_xy),2), round(Dist(robot1_xy, robot4_xy),2), round(Dist(robot2_xy, robot3_xy),2), round(Dist(robot2_xy, robot4_xy),2), round(Dist(robot3_xy, robot4_xy),2)]
    dist_sub = rospy.Subscriber('four_robots_dist', Float32MultiArray, dist_callback, queue_size=1)

    robot1_marker_pub = rospy.Publisher('robot4/robot1_visualization_marker_array', MarkerArray, queue_size=1)
    robot2_marker_pub = rospy.Publisher('robot4/robot2_visualization_marker_array', MarkerArray, queue_size=1)
    robot3_marker_pub = rospy.Publisher('robot4/robot3_visualization_marker_array', MarkerArray, queue_size=1)
    robot4_marker_pub = rospy.Publisher('robot4/robot4_visualization_marker_array', MarkerArray, queue_size=1)
    rate = rospy.Rate(100)
    while not rospy.is_shutdown():
        if (dist[2] > Range and dist[4] > Range and dist[5] > Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 1.0, 0.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 1.0, 0.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 1.0, 0.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 1.0, 0.0)
        elif (dist[2] <= Range and dist[4] > Range and dist[5] > Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 0.0, 1.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 1.0, 0.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 1.0, 0.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] > Range and dist[4] <= Range and dist[5] > Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 1.0, 0.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 0.0, 1.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 1.0, 0.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] > Range and dist[4] > Range and dist[5] <= Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 1.0, 0.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 1.0, 0.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 0.0, 1.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] <= Range and dist[4] <= Range and dist[5] > Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 0.0, 1.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 0.0, 1.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 1.0, 0.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] <= Range and dist[4] > Range and dist[5] <= Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 0.0, 1.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 1.0, 0.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 0.0, 1.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] > Range and dist[4] <= Range and dist[5] <= Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 1.0, 0.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 0.0, 1.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 0.0, 1.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        elif (dist[2] <= Range and dist[4] <= Range and dist[5] <= Range):
            robot1_markerArray = PubMarker(robot1_xy, "robot1", Range, 0.0, 1.0)
            robot2_markerArray = PubMarker(robot2_xy, "robot2", Range, 0.0, 1.0)
            robot3_markerArray = PubMarker(robot3_xy, "robot3", Range, 0.0, 1.0)
            robot4_markerArray = PubMarker(robot4_xy, "robot4", Range, 0.0, 1.0)
        robot1_marker_pub.publish(robot1_markerArray)
        robot2_marker_pub.publish(robot2_markerArray)
        robot3_marker_pub.publish(robot3_markerArray)
        robot4_marker_pub.publish(robot4_markerArray)
    rospy.spin()