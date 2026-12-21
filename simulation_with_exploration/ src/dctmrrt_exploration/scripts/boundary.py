#!/usr/bin/env python3
import rospy
import tf
import numpy as np
from copy import copy
from geometry_msgs.msg import Point, PolygonStamped, Polygon, PointStamped
from std_msgs.msg import Header
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from time import time

#############################################################
recordedPoints     = []
boundary_Pts       = []
odomPts            = [0.0, 0.0]
explorationStart   = False

def recordedPointsCallback(data):
    global recordedPoints, dataLength, explorationStart
    
    if len(recordedPoints) < 4:
        tempPoints = Point()
        tempPoints.x = data.point.x
        tempPoints.y = data.point.y
        tempPoints.z = data.point.z
        recordedPoints.append(tempPoints)
        dataLength += 1
    else:
        if explorationStart:
            explorationStart = False

#############################################################
def listenOdomCallback(data, args):
    global odomPts
    odomPts = [data.pose.pose.position.x, data.pose.pose.position.y]
#############################################################

def boundaryMapInfoCallback(data):
    global boundary_Pts
    map_resolution = data.info.resolution
    map_width      = data.info.height
    map_height     = data.info.width
    pos_origin_x   = data.info.origin.position.x
    pos_origin_y   = data.info.origin.position.y
    # derive a rectangular boundary that fully encloses the map grid, inset slightly so points stay inside it
    if len(boundary_Pts) < 4:
        boundary_Pts.append(np.array([((map_width*map_resolution)*-1.0)-pos_origin_x+0.01,((map_height*map_resolution)*1.0)+pos_origin_y-0.01]))
        boundary_Pts.append(np.array([((map_width*map_resolution)*-1.0)-pos_origin_x+0.01,((map_height*map_resolution)*-1.0)-pos_origin_y+0.01]))
        boundary_Pts.append(np.array([((map_width*map_resolution)*1.0)+pos_origin_x-0.01,((map_height*map_resolution)*-1.0)-pos_origin_y+0.01]))
        boundary_Pts.append(np.array([((map_width*map_resolution)*1.0)+pos_origin_x-0.01,((map_height*map_resolution)*1.0)+pos_origin_y-0.01]))

#############################################################
def node():
    # decide the global parameter for the data and workign on the necessary things for the data
    global recordedPoints, dataLength, boundary_Pts, odomPts, explorationStart
    rospy.init_node('exploration_boundary', anonymous=False)

    # define the rosparam
    mapFrame      = rospy.get_param('~map_frame', 'map')   # the name frame boundary going to be published on
    n_point       = rospy.get_param('~n_point', 4) # the number of the boundary point going to be created
    topicInput    = rospy.get_param('~topicInput', '/clicked_point') # the number of the boundary point going to be created
    topicOutput   = rospy.get_param('~topicOutput', '/exploration_boundary') # specify the topic which the node is going to published into the list
    frequency     = rospy.get_param('~frequency', 1.0)     # number of the rate listening to the ros param
    timeInterval  = rospy.get_param('~timeInterval', 5.0)   # the name frame boundary going to be published on    # define the odom capture time
    mapTopic      = rospy.get_param('~mapTopic', '/map')   # the  name of the topic map subscribe to.
    odom_topic    = rospy.get_param('~odom_topic_startpts', '/tb3_2/odom')   # odom topic for defining pts
    robot_frame   = rospy.get_param('~robot_frame', '/tb3_1/base_footprint')   # footprint for converting tf
    startSignal   = rospy.get_param('~startSignal', '/explore_start') # the number of the boundary point going to be created

    # preprocess some of the data
    rate = rospy.Rate(frequency)
    dataLength = n_point
    rospy.Subscriber(topicInput, PointStamped, recordedPointsCallback)
    rospy.Subscriber(mapTopic, OccupancyGrid, boundaryMapInfoCallback)
    listener = tf.TransformListener()
    rospy.Subscriber(odom_topic, Odometry, listenOdomCallback, callback_args=[listener, mapFrame])
    clicked_point_pub     = rospy.Publisher(topicInput, PointStamped, queue_size = 100)
    startSignal           = rospy.Publisher(startSignal, Bool, queue_size=1)


    # start working on the autoInputPoint
    while len(boundary_Pts) < 4:
        rospy.sleep(1.0)
        print(boundary_Pts)
        print('waiting for the boundary points to be calculated')
        pass
    # now publishing the clicked point.
    rospy.sleep(0.75)
    
    for point in boundary_Pts:
        pub_point1 = PointStamped()
        pub_point1.header.frame_id = mapFrame
        pub_point1.point.x = float(point[0])
        pub_point1.point.y = float(point[1])
        pub_point1.point.z = 0.0
        clicked_point_pub.publish(pub_point1)
        rospy.sleep(0.5)

    pub_point2 = PointStamped()
    pub_point2.header.frame_id = mapFrame
    pub_point2.point.x = float(odomPts[0])
    pub_point2.point.y = float(odomPts[1])
    pub_point2.point.z = 0.0
    clicked_point_pub.publish(pub_point2)
    rospy.sleep(0.7)
    explorationStart = True

    rospy.loginfo('boundary polygon: received all ' + str(n_point) + ' points from the user')

    boundaryPolygon  = rospy.Publisher(topicOutput, PolygonStamped, queue_size=10)
    start_time = rospy.get_rostime().secs
    nextTimeReport = start_time + timeInterval
    rospy.loginfo('--- >>> the exploration starts at time: %.2f ' %(start_time))
    while not rospy.is_shutdown():
        if explorationStart:
            start_msg = Bool()
            start_msg.data = explorationStart
            startSignal.publish(start_msg)

            # now start workign on publishing theboudnary geometry point
            header = Header()
            boundaryList = PolygonStamped()
            boundaryPoints = Polygon()
            
            boundaryPoints.points = copy(recordedPoints)
            boundaryList.polygon = boundaryPoints

            header.frame_id = mapFrame
            header.stamp = rospy.Time.now()
            boundaryList.header = header

            boundaryPolygon.publish(boundaryList)
            
            if nextTimeReport <= rospy.get_rostime().secs:
                rospy.loginfo('--- >>> current time: %.2f    time elapsed: %.2f' %(rospy.get_rostime().secs, rospy.get_rostime().secs-start_time))
                nextTimeReport = rospy.get_rostime().secs + timeInterval
        else:
            # stop exploration if needed
            rospy.loginfo('--- >>> STOP EXPLORATION AT CURRENT TIME: %.2f' %(rospy.get_rostime().secs))
            rospy.loginfo('--- >>> EXPLORATION TIME ELAPSED        : %.2f' %(rospy.get_rostime().secs-start_time))
            # broadcast the stop signal
            stop_msg = Bool()
            stop_msg.data = explorationStart
            startSignal.publish(stop_msg)

#############################################################
if __name__ == '__main__':
    try:
        node()
    except rospy.ROSInterruptException:
        pass
 
 