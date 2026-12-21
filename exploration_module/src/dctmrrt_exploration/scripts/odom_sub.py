#!/usr/bin/env python3

#--------Include modules---------------
import rospy
import random
import time
import tf
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header
from copy import copy
from numpy import array
from nav_msgs.msg import Odometry
from numpy.linalg import norm
import numpy as np


# Subscribers' callbacks------------------------------
listener = []
global_frame = ''
first_run = False
previous_x = 0.0
previous_y = 0.0

# accumulates total distance traveled by integrating odometry position deltas
def odom_callback(data):
	global listener, global_frame, first_run, previous_x, previous_y, total_distance
	if first_run == True:
		previous_x = data.pose.pose.position.x
		previous_y = data.pose.pose.position.y
	x = data.pose.pose.position.x
	y = data.pose.pose.position.y
	d_increment = np.sqrt(((x - previous_x)*(x - previous_x)) + ((y - previous_y)*(y - previous_y)))
	total_distance = total_distance + d_increment
	first_run = False
	previous_x = x
	previous_y = y
# Node----------------------------------------------

def node():
	global listener, global_frame, first_run, previous_x, previous_y, total_distance
	rospy.init_node('odomCheck', anonymous=False)

	map_topic                = rospy.get_param('~global_frame','map')
	robot_name               = rospy.get_param('~robot_name','multijackal_01')	
	message_time_interval    = rospy.get_param('~message_time_interval',4.0)

	sub       = rospy.Subscriber(robot_name + "/odometry/filtered", Odometry, odom_callback)
#-------------------------------------------------------------------------
	first_run = True
	previous_x = 0.0
	previous_y = 0.0
	total_distance = 0.0
#------------------------------------------------------------------------- 	
	next_assign_time   = rospy.get_rostime().secs
	next_time_interval = rospy.get_rostime().secs
	time_interval_due = False
	while not rospy.is_shutdown():
		if next_time_interval <= rospy.get_rostime().secs:
			time_interval_due = True
			next_time_interval = rospy.get_rostime().secs + message_time_interval
#------------------------------------------------------------------------- 
		if time_interval_due:
			print("Robot - %s  total distance traveled: %.2fm" %(robot_name, total_distance))
			time_interval_due = False
#-------------------------------------------------------------------------
#-------------------------------------------------------------------------

if __name__ == '__main__':
    try:
        node()
    except rospy.ROSInterruptException:
        pass
 