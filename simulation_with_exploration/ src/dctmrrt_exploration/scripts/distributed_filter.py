#!/usr/bin/env python3

# --------Include modules---------------
import rospy
import tf
import numpy as np
from copy import copy
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool
from geometry_msgs.msg import PointStamped
from numpy import array, vstack, delete, round
from distributed_functions import checkingAvailableRobot, getNeighborPosition, calculateCentroidDistance
from distributed_functions import calculateNearestRobot,  calculateNearestRobotTime, calculateValidSoftList, determineRobotMinReject
from functions import gridValue, checkWithinTrajectory, informationGain, gridValueMergedMap, calculateLocationDistance, gridValueMax, filterCentroidDistance, radiusAreaCheck
from sklearn.cluster import MeanShift
from dctmrrt_exploration.msg import PointArray, invalidArray
from relative_transform import getTransformedInvalidPoint, getTransformedDetectedPoint

# Subscribers' callbacks------------------------------
mapData             = OccupancyGrid()
indv_globalCostMap  = OccupancyGrid()
localmaps           = OccupancyGrid()
currentPos          = {}
frontiers           = []
sharedPosition      = []
sharedGoalNeighbour = []
invalidFrontier     = []
soft_filter_list    = []
centroid_timeStart  = []
trajectoryList      = []
idleStuckSignal      = False
startStopSignal      = True

def listenIdleStuckSignalCallback(data):
    global idleStuckSignal
    idleStuckSignal  =  data.data

def detectedPtsCallBack(data):
    global frontiers, min_distance, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name
    # check the header of the detected point
    X, Y, Z, ownself = getTransformedDetectedPoint(data, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
    if len(frontiers) > 0:
        frontiers = vstack((frontiers, [array([X, Y])]))
    else:
        frontiers = [array([X, Y])]

def invalidCallBack(data):
    global invalidFrontier, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name
    for point in data.points:
        X, Y, Z, ownself = getTransformedInvalidPoint(point, data.robot_id, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
        addData = True
        for j2 in range(0, len(invalidFrontier)):
            if calculateLocationDistance(array([X,Y]), invalidFrontier[j2]) < 0.1:
                addData = False
                break
        if addData:
            invalidFrontier.append(array([X, Y]))

def globalCostMapCallBack(data):
    global indv_globalCostMap
    indv_globalCostMap = data

def startSignalCallBack(data):
    global startStopSignal
    startStopSignal=data.data

def mapCallBack(data):
    global mapData
    mapData=data

def sharedGoalCallback(data):
    global sharedGoalNeighbour, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name
    X, Y, Z, ownself = getTransformedDetectedPoint(data, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
    if len(sharedGoalNeighbour) == 0:
        sharedGoalNeighbour = [{'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z}]
    else:
        sharedGoalNeighbour.append({'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z})

def sharedPositionCallback(data):
    global sharedPosition, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name, trajectoryList, currentPos
    X, Y, Z, ownself = getTransformedDetectedPoint(data, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
    if len(sharedPosition) == 0:
        sharedPosition = [{'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z}]
    else:
        sharedPosition.append({'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z})

    if len(trajectoryList) == 0:
        if robot_name != data.header.frame_id:
            trajectoryList = [{'point':array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id}]
        else:
            currentPos = {'position': array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id}
    else:
        if robot_name != data.header.frame_id:
            trajectoryList.append({'point':array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id})
        else:
            currentPos = {'position': array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id}

            
#---------------------------------------------------------------------------------------------------------------


def node():
    global frontiers, mapData, indv_globalCostMap, localmaps, \
        invalidFrontier, sharedPosition, sharedGoalNeighbour,soft_filter_list,\
            centroid_timeStart, idleStuckSignal, predefinedRobotList1, predefinedRobotList2, initialRobotPose,\
            robot_name, trajectoryList, minRejectDistance, initialLocalRobotPose, startStopSignal, currentPos
    # common_map
    rospy.init_node('distributed_filter', anonymous=False)

    # fetching all parameters
    map_topic               = rospy.get_param('~map_topic', '/map')
    costmap_threshold       = rospy.get_param('~costmap_clearing_threshold', 70)
    cutOff_distance         = rospy.get_param('~cutOff_distance', 20.0)
    hysteresis_radius       = rospy.get_param('~hysteresis_radius',3.0)			#at least as much as the laser scanner range
    # info_radius can be smaller than the laser scanner range: smaller means less computation time, but too small makes info gain inaccurate
    info_radius             = rospy.get_param('~info_radius', 1.0)
    detected_pts            = rospy.get_param('~detected_pts', '/detected_points')
    frontiers_topic         = rospy.get_param('~frontiers', '/frontiers')
    centroids_topic         = rospy.get_param('~centroids', '/centroids')
    filtered_points_topic   = rospy.get_param('~filtered_points', '/filtered_points')
    robot_name              = rospy.get_param('~robot_name', 'robot1')
    odom_pub_topic          = rospy.get_param('~odom_pub_topic', '/shared_position')	
    goal_pub_topic          = rospy.get_param('~goal_pub_topic', '/shared_goals')	
    namespace_prefix        = rospy.get_param('~namespace_prefix', 'tb3')
    rateHz                  = rospy.get_param('~rate', 100)
    global_costmap_topic    = rospy.get_param('~global_costmap_topic', '/move_base_node/global_costmap/costmap')
    bandwith_cluster        = rospy.get_param('~bandwith_cluster', 0.3)
    infoGainThreshold       = rospy.get_param('~infoGainThreshold', 0.2)
    inv_frontier_topic      = rospy.get_param('~invalid_frontier','/invalid_points')	
    inv_centroid_topic      = rospy.get_param('~invalid_centroids','/invalid_centroids')	
    startSignalTopic 	    = rospy.get_param('~startSignalTopic', '/explore_start') # start stop signal for the robot
    idleStuckSignalTopic    = rospy.get_param('~idleStuckSignalTopic', robot_name + '/idleStuckTopic')	
    idleStuckRecoveryTime   = rospy.get_param('~idleStuckRecoveryTime',20.0)	
    centroid_color          = rospy.get_param('~centroid_color', "0.0,1.0,0.0")	
    minRejectDistance       = rospy.get_param('~minRejectDistance', 2.0)
    frontierPartition       = rospy.get_param('~frontierPartition',True)
    addFilteredFrontier     = rospy.get_param('~addFilteredFrontier',True)
    trajectoryHistoryDuration = rospy.get_param('~trajectoryHistoryDuration', 500.0)
    trajectoryStartDelay    = rospy.get_param('~trajectoryStartDelay', 60.0)
    keepTimePosGoal         = rospy.get_param('~keepTimePosGoal', 20.0)
    initialRobotPosition    = rospy.get_param('~initialRobotPosition', "tb3_0:0.01,0.02,0.03;tb3_2:0.01,0.02,0.03")
    initialLocalRobotPos    = rospy.get_param('~initialLocalRobotPos', "tb3_0:0.01,0.02,0.03;tb3_2:0.01,0.02,0.03")
    debug1                  = rospy.get_param('~debug1',False)
    debug2                  = rospy.get_param('~debug2',False)
    debug3                  = rospy.get_param('~debug3',False)
#---------------------------------------------------------------------------------------------------------------
    rate = rospy.Rate(rateHz)
#---------------------------------------------------------------------------------------------------------------
    trajectoryList        = []
    predefinedRobotList1  = []
    predefinedRobotList2  = []
    initialRobotPose      = []
    initialLocalRobotPose = []
    invalidFrontier       = []
#---------------------------------------------------------------------------------------------------------------
    rospy.Subscriber(map_topic, OccupancyGrid, mapCallBack)
    rospy.Subscriber(inv_frontier_topic, invalidArray, invalidCallBack)
    rospy.Subscriber(odom_pub_topic, PointStamped, sharedPositionCallback)
    rospy.Subscriber(goal_pub_topic, PointStamped, sharedGoalCallback)
    rospy.Subscriber(idleStuckSignalTopic, Bool, listenIdleStuckSignalCallback)
    rospy.Subscriber(global_costmap_topic, OccupancyGrid, globalCostMapCallBack)
    rospy.Subscriber(startSignalTopic, Bool, startSignalCallBack)
    
#---------------------------------------------------------------------------------------------------------------
    # now obtain the robot location and perform the local relative occupancy calculation
    for chunk in initialRobotPosition.split(";"):
        stringSplit2 = chunk.split(":")
        predefinedRobotList1.append(stringSplit2[0])
        initialRobotPose.append([float(yy) for yy in stringSplit2[1].split(",")])   

    for chunk in initialLocalRobotPos.split(";"):
        stringSplit2 = chunk.split(":")
        predefinedRobotList2.append(stringSplit2[0])
        initialLocalRobotPose.append([float(yy) for yy in stringSplit2[1].split(",")])   

#---------------------------------------------------------------------------------------------------------------

    rospy.loginfo('waiting for  ' + robot_name + ' for subscribing global and local map')
    # wait if map is not received yet
    while (len(mapData.data) < 1):
        rospy.loginfo('Waiting for the map: ' + map_topic)
        rospy.sleep(0.1)
        pass

    while (len(indv_globalCostMap.data) < 1):
        rospy.loginfo('Waiting for the costmap: ' + global_costmap_topic)
        rospy.sleep(0.1)
        pass
#---------------------------------------------------------------------------------------------------------------
    rospy.Subscriber(detected_pts, PointStamped, detectedPtsCallBack)
    
    pub             = rospy.Publisher('/'+robot_name+frontiers_topic, Marker, queue_size=10)
    pub2            = rospy.Publisher('/'+robot_name+centroids_topic, Marker, queue_size=10)
    filterpub       = rospy.Publisher(filtered_points_topic, PointArray, queue_size=10)
    invCenPub       = rospy.Publisher(inv_centroid_topic, Marker, queue_size=10)
    
    rospy.loginfo("the map and global costmaps of robot:" + robot_name +  " are received ...")
#---------------------------------------------------------------------------------------------------------------
    # wait if no frontier is received yet
    while len(frontiers) < 1:
        pass

    points = Marker()
    points_clust = Marker()
# Set the frame ID and timestamp.  See the TF tutorials for information on these.
    points.header.frame_id = mapData.header.frame_id
    points.header.stamp = rospy.Time.now()

    points.ns = "frontiers"
    points.id = 0

    points.type = Marker.POINTS

# Set the marker action for latched frontiers.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
    points.action = Marker.ADD

    points.pose.orientation.w = 1.0

    points.scale.x = 0.2
    points.scale.y = 0.2

    points.color.r = 255.0/255.0
    points.color.g = 255.0/255.0
    points.color.b = 0.0/255.0

    points.color.a = 0.5
    points.lifetime = rospy.Duration()

    p = Point()

    p.z = 0

    pp = []
    pl = []

    points_clust.header.frame_id = mapData.header.frame_id
    points_clust.header.stamp = rospy.Time.now()

    points_clust.ns = "centroid"
    points_clust.id = 4

    points_clust.type = Marker.POINTS

# Set the marker action for centroids.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
    centoid_color_list  = centroid_color.split(",")
    points_clust.action = Marker.ADD
    points_clust.pose.orientation.w = 1.0
    points_clust.scale.x = 0.4
    points_clust.scale.y = 0.4
    points_clust.color.r = float(centoid_color_list[0])
    points_clust.color.g = float(centoid_color_list[1])
    points_clust.color.b = float(centoid_color_list[2])

    points_clust.color.a = 1
    points_clust.lifetime = rospy.Duration()

    temppoint = PointStamped()
    temppoint.header.frame_id = mapData.header.frame_id
    temppoint.header.stamp = rospy.Time(0)
    temppoint.point.z = 0.0

    arraypoints = PointArray()
    tempPoint = Point()
    tempPoint.z = 0.0
    
    inv_points = Marker()
    inv_points.header.frame_id = mapData.header.frame_id
    inv_points.header.stamp = rospy.Time.now()
    inv_points.ns   = "invalidCentroid"
    inv_points.id   = 0
    inv_points.type = Marker.POINTS
    # Set the marker action for latched frontiers.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
    inv_points.action = Marker.ADD
    inv_points.pose.orientation.w = 1.0
    inv_points.scale.x  = 0.4
    inv_points.scale.y  = 0.4
    inv_points.color.r  = 255.0/255.0
    inv_points.color.g  = 0.0/255.0
    inv_points.color.b  = 255.0/255.0
    inv_points.color.a  = 0.5
    inv_points.lifetime = rospy.Duration()
        
    invalid_goal_array           = invalidArray()
    invalid_goal_array.robot_id  = robot_name
    invalid_goal_array.points    = []
# -------------------------------------------------------------------------
# ---------------------     Main   Loop     -------------------------------
# -------------------------------------------------------------------------
    while len(currentPos) < 1:
        pass
    idleStuckSignalTime = rospy.get_rostime().secs
    filterStartTime     = rospy.get_rostime().secs
    idleStuckFlag       = False
    initialIDleFlag     = True
    lastTime            = 0.0
    while not rospy.is_shutdown():
        if startStopSignal:
            # now checking the idle stuck sigal of the robot
            if idleStuckFlag == False:
                if idleStuckSignal == True:
                    idleStuckFlag       = True
                    idleStuckSignalTime = rospy.get_rostime().secs
                else:
                    idleStuckSignalTime = rospy.get_rostime().secs
            else:            
                if (rospy.get_rostime().secs - idleStuckSignalTime) > idleStuckRecoveryTime:
                    idleStuckFlag   = False
                    idleStuckSignal = False
                    initialIDleFlag = False
                if lastTime != (rospy.get_rostime().secs - idleStuckSignalTime):
                    print("### initializing recovery of robot %s idling by publishing more points - %.2f time" %(robot_name, rospy.get_rostime().secs - idleStuckSignalTime))
                    lastTime = rospy.get_rostime().secs - idleStuckSignalTime

            currentRosTime        = rospy.Time.now()
            sharedPosition        = [item for item in sharedPosition if item['timestamp'] > (currentRosTime - rospy.Duration(keepTimePosGoal))]    # make sure the goal does not exceed 5 seconds
            sharedGoalNeighbour   = [item for item in sharedGoalNeighbour if item['timestamp'] > (currentRosTime - rospy.Duration(keepTimePosGoal))]
            # -------------------------------------------------------------------------
            robots_list             = checkingAvailableRobot(namespace_prefix, [frontiers_topic])
            # -------------------------------------------------------------------------
            valid_robot_pos_list      = []
            valid_position_list       = []
            valid_robot_goal_list     = []
            valid_goal_list           = []
            for neighbour_robot1 in robots_list:
                output1 = getNeighborPosition(neighbour_robot1, sharedPosition)
                if output1[0]:
                    valid_robot_pos_list.append(neighbour_robot1)
                    valid_position_list.append([output1[1], output1[2]])
            for neighbour_robot2 in robots_list:  	
                output2 = getNeighborPosition(neighbour_robot2, sharedGoalNeighbour)
                if output2[0]:                
                    valid_robot_goal_list.append(neighbour_robot2)
                    valid_goal_list.append([output2[1], output2[2]])
                else:
                    if debug1:
                        print("robot %s - unable to retrieve the data" %(neighbour_robot2))

            expired_time = rospy.get_rostime().secs - trajectoryHistoryDuration
            if expired_time < 0.0:
                expired_time = 0.0
            trajectoryList = [i for i in trajectoryList if (i['time'] > expired_time)]

            # -------------------------------------------------------------------------
            if debug2:
                print("now working on new cycle of the filtering process at time: %.3f" %(rospy.get_rostime().secs))
            # -------------------------------------------------------------------------
            # Clustering frontier points
            raw_centroids = []
            front = copy(frontiers)

            if debug2:
                startTime = rospy.get_rostime().secs
            if len(front) > 1:
                ms = MeanShift(bandwidth=bandwith_cluster)
                ms.fit(front)
                raw_centroids = ms.cluster_centers_  # centroids array is the centers of each cluster
            # if there is only one frontier no need for clustering, i.e. centroids=frontiers
            if len(front) == 1:
                raw_centroids = front

            if debug2:
                print(">> The compute time for clustering took around %.4fs" %(rospy.get_rostime().secs - startTime))
                print(">>>>>>>>>>>>> now processing centroid distance for  - %s >>>>>>>>>>>>>" %(robot_name))
            

            if addFilteredFrontier:
                if len(soft_filter_list) > 0 and len(raw_centroids) > 0:
                    # re-add previously soft-filtered (deferred) centroids back into this cycle's candidates
                    raw_centroids = vstack((raw_centroids, array(soft_filter_list)))

            soft_filter_list = []
            centroids = []
            if frontierPartition:
                min_distance               = info_radius * 1.0
                hysteresis_radius_weight   = 1.5
                if len(raw_centroids) >= 2:
                    if not idleStuckFlag:
                        for jjj in range(0, len(raw_centroids)):
                            if calculateLocationDistance(raw_centroids[jjj], currentPos['position']) >= (hysteresis_radius):
                                free_valid_goal, goal_nearest_robot1 = calculateNearestRobot(raw_centroids[jjj], robot_name, \
                                    valid_robot_pos_list, valid_position_list, hysteresis_radius*hysteresis_radius_weight, min_distance)
                                if free_valid_goal:
                                    valid_voronoi_flag1, nearest_robot1 = calculateCentroidDistance(raw_centroids[jjj], \
                                        robot_name, valid_robot_pos_list, valid_position_list, hysteresis_radius*hysteresis_radius_weight, cutOff_distance)

                                    # check the condition of the voronoi and robot
                                    if nearest_robot1 != robot_name and valid_voronoi_flag1:
                                        if debug2:
                                            print("---=== [%f, %f]  not the nearest robot but cut off distance condition met. "  %(raw_centroids[jjj][0],raw_centroids[jjj][1]))
                                    if valid_voronoi_flag1:
                                        centroids.append(raw_centroids[jjj].copy())
                                        if debug1:
                                            print("+++ add the point [%f, %f] into centroid list" %(raw_centroids[jjj][0],raw_centroids[jjj][1]))
                                    else:
                                        if calculateValidSoftList(soft_filter_list, raw_centroids[jjj], distanceTolerance=0.5):
                                            soft_filter_list.append(raw_centroids[jjj].copy())
                                        if debug1:
                                            print("--- the point [%f, %f] belongs to %s the centroid list" %(raw_centroids[jjj][0],raw_centroids[jjj][1], nearest_robot1))
                                else:
                                    if calculateValidSoftList(soft_filter_list, raw_centroids[jjj], distanceTolerance=0.5):
                                        soft_filter_list.append(raw_centroids[jjj].copy())
                                    if debug2:
                                        print("--- Frontier [%f,%f] is near to other robot %s goal" %(raw_centroids[jjj][0],raw_centroids[jjj][1],goal_nearest_robot1))
                            else:
                                centroids.append(raw_centroids[jjj].copy())
                    else:
                        if initialIDleFlag:
                            centroids = copy(raw_centroids)
                        else:
                            filteredCentroid = filterCentroidDistance(raw_centroids, currentPos, hysteresis_radius*2.5)
                            centroids = copy(filteredCentroid)
                else:
                    centroids = copy(raw_centroids)
            else:
                centroids = copy(raw_centroids)
            # copy the frontiers
            frontiers = copy(centroids)
            # -------------------------------------------------------------------------
            # clearing old frontiers            
            if debug1 or debug2:
                startTime = rospy.get_rostime().secs
            #############################################################################################
            count_valid_centroids    = 0
            count_invalid_centroids  = 0
            countFlag1 = 0
            countFlag2 = 0
            countFlag3 = 0
            countFlag4 = 0
            #############################################################################################
            z = 0
            centroid_length = len(centroids)
            #############################################################################################
            while z < len(centroids):
                cond1 = False   # check invalid condition
                cond2 = False   # info gain
                cond3 = False   # costmap
                cond4 = False
                temppoint.point.x = centroids[z][0]
                temppoint.point.y = centroids[z][1]
                #---------------------------------------------------------------------------------------------------------------
                # invalid points detection
                for jj in range(0, len(invalidFrontier)):
                    try:
                        if calculateLocationDistance(array([centroids[z][0], centroids[z][1]]), invalidFrontier[jj]) < 0.01:
                            cond1 = True
                    except:
                        print(" @@@@@@@@@@@@@@ point -> %d got problem with the following point: [%f %f]" %(jj, temppoint.point.x, temppoint.point.y))
                #---------------------------------------------------------------------------------------------------------------
                # information gain check.
                if ((filterStartTime + trajectoryStartDelay) <= rospy.get_rostime().secs):
                    withinOthersTrajectory, indexTraj, trajDistance     =   checkWithinTrajectory(array([centroids[z][0], centroids[z][1]]), trajectoryList, minRejectDistance)
                    if not withinOthersTrajectory:
                        infoGain               = informationGain(mapData, array([centroids[z][0], centroids[z][1]]), info_radius*0.5)
                        if infoGain < infoGainThreshold:
                            cond2 = True
                        else:
                            mapDataValue           = gridValueMax(mapData, array([temppoint.point.x, temppoint.point.y]), costmap_threshold)
                            if mapDataValue > costmap_threshold:
                                cond3 = True
                            else:
                                costmapValue           = gridValueMax(indv_globalCostMap, array([temppoint.point.x, temppoint.point.y]), costmap_threshold)
                                if costmapValue > costmap_threshold:
                                    cond3 = True

                            if debug3:
                                if infoGain > 0.01:
                                    print('information gain for [%f %f] is %f' %(centroids[z][0], centroids[z][1], infoGain))
                    else:
                        if robot_name == trajectoryList[indexTraj]['robot']:
                            print("--- !!!!! --- same robot name detected  %s " %(robot_name))
                        cond4 = True
                        if debug2:
                            print('---++++++---')
                            print("input data: %.2f, %.2f" %(centroids[z][0], centroids[z][1]   ))
                            print("trajectory data: %2f, %2f" %(trajectoryList[indexTraj]['point'][0], trajectoryList[indexTraj]['point'][1]))
                            print("ditance difference: %.4f" %(trajDistance))
                            print('---++++++---')
                            
                else:
                    infoGain               = informationGain(mapData, array([temppoint.point.x, temppoint.point.y]), info_radius*0.5)

                    if infoGain < infoGainThreshold:
                        cond2 = True
                    else:
                        mapDataValue        = gridValueMax(mapData, array([temppoint.point.x, temppoint.point.y]), costmap_threshold)

                        if mapDataValue > costmap_threshold:
                            cond4 = True
                        else:
                            costmapValue           = gridValueMax(indv_globalCostMap, array([temppoint.point.x, temppoint.point.y]), costmap_threshold)
                            if costmapValue > costmap_threshold:
                                cond3 = True

                #---------------------------------------------------------------------------------------------------------------                
                if (cond1 or cond2 or cond3 or cond4):
                    if cond1:
                        countFlag1 += 1
                    if cond2:
                        countFlag2 += 1
                    if cond3:
                        countFlag3 += 1
                    if cond4:
                        countFlag4 += 1
                    # now delete the centroids from the data
                    centroids  = delete(centroids, (z), axis=0)
                    z          = z-1 
                    count_invalid_centroids += 1
                else:
                    count_valid_centroids += 1
                z += 1

            if debug2:
                print("filtering the centroid error message - [1-(%d) 2-(%d) 3-(%d) 4-(%d)]" %(countFlag1, countFlag2, countFlag3, countFlag4))
            if debug3:
                print(">>>> robot %s has %d valid and removed %d invalid frontier out of %d frontiers" %(robot_name, count_valid_centroids, count_invalid_centroids, centroid_length))
            if debug1 or debug2:
                print(">> The time to compute centroids and info gain took around %.4fs" %(rospy.get_rostime().secs - startTime))
            # -------------------------------------------------------------------------
            # publishing
            arraypoints.points = []
            for iii in range(0, len(centroids)):
                invalidPts = False
                try:
                    for jjj in range(0, len(invalidFrontier)):
                        if calculateLocationDistance(invalidFrontier[jjj], array(centroids[iii])) < 0.1:
                            invalidPts = True
                except:
                    print('== WARNING == >>> calculate invalid distance encountered invalid index. Ignoring index: %d' %(jjj))
                if not invalidPts:
                    tempPoint.x = round(centroids[iii][0],2)
                    tempPoint.y = round(centroids[iii][1],2)
                    arraypoints.points.append(copy(tempPoint))
            # publishing the points for the centroids
            filterpub.publish(arraypoints)
            # declare the points for the arraypoints
            pp = []
            p1     = Point()
            p1.z   = 0.0
            p2     = Point()
            p2.z   = 0.0
            for q1 in range(0, len(frontiers)):
                if q1 < len(frontiers):  # sometimes memory leaks and overwrite the original length
                    p1.x = frontiers[q1][0]
                    p1.y = frontiers[q1][1]
                    pp.append(copy(p1))
            points.points = pp
            pp = []
            for q2 in range(0, len(centroids)):
                p2.x = centroids[q2][0]
                p2.y = centroids[q2][1]
                pp.append(copy(p2))
            #---------------------------------------------------------------------------------------------------------------
            points_clust.points = pp
            for j1 in range(0, len(invalidFrontier)):
                pointTemp_inv     = Point()
                pointTemp_inv.x   = invalidFrontier[j1][0]
                pointTemp_inv.y   = invalidFrontier[j1][1]
                invalid_goal_array.points.append(copy(pointTemp_inv))
            #---------------------------------------------------------------------------------------------------------------
                
            inv_points.points = copy(invalid_goal_array.points)
            invCenPub.publish(inv_points)
            pub.publish(points)
            pub2.publish(points_clust)
        else:
            rospy.sleep(0.5)
#---------------------------------------------------------------------------------------------------------------

if __name__ == '__main__':
    try:
        node()
    except rospy.ROSInterruptException:
        pass
