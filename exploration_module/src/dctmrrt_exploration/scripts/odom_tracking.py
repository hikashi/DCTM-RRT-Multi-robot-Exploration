#!/usr/bin/env python3
import rospy
import rosnode
import tf
import numpy as np
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, PolygonStamped, Polygon, PointStamped
from std_msgs.msg import Bool
from time import time
from distributed_functions import checkingAvailableRobot
#############################################################
odom_list          = []
recordedPoints     = []
distance_list      = []
explorationStart   = False
#############################################################

def odomCallback(data, args):
    global odom_list
    # args: 0 - number of robots, 1 - index of robot, 2 - listener, 3 - global_frame
    if len(odom_list) == 0:
        for i in range(0, args[0]):
            odom_list.append({'current_pos': [], 'distance': 0.0, 'first_run':True})
    cond    = 0
    attempt = 0
    while cond == 0 and attempt < 10:
        try:
            (trans, rot) = args[2].lookupTransform(args[3], data.header.frame_id, rospy.Time(0.5))
            cond = 1
        except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            cond == 0
        attempt += 1
    if attempt > 10 and cond == 0:
        print("~~~ not getting any message from the TF. skipping data and not updating the list")
    else:
        print("performed the data transformed for the data")
        if odom_list[args[1]]['first_run'] == True:
            odom_list[args[1]]['current_pos']  = [trans[0], trans[1]]

        x = trans[0]
        y = trans[1]

        d_increment = np.sqrt(((x - odom_list[args[1]]['current_pos'][0])*(x - odom_list[args[1]]['current_pos'][0])) + \
             ((y - odom_list[args[1]]['current_pos'][1])*(y - odom_list[args[1]]['current_pos'][1])))
        odom_list[args[1]]['distance'] = odom_list[args[1]]['distance'] + d_increment
        odom_list[args[1]]['first_run'] = False
        odom_list[args[1]]['current_pos']  = [x, y]

def odomCallback2(data, args):
    global odom_list
    # args: 0 - number of robots, 1 - index of robot, 2 - listener, 3 - global_frame
    if len(odom_list) == 0:
        for i in range(0, args[0]):
            odom_list.append({'current_pos': [], 'distance': 0.0, 'first_run':True})

    x = data.pose.pose.position.x
    y = data.pose.pose.position.y

    if odom_list[args[1]]['first_run'] == True:
        odom_list[args[1]]['current_pos']  = [x, y]


    d_increment = np.sqrt(((x - odom_list[args[1]]['current_pos'][0])*(x - odom_list[args[1]]['current_pos'][0])) + \
            ((y - odom_list[args[1]]['current_pos'][1])*(y - odom_list[args[1]]['current_pos'][1])))
    odom_list[args[1]]['distance'] = odom_list[args[1]]['distance'] + d_increment
    odom_list[args[1]]['first_run'] = False
    odom_list[args[1]]['current_pos']  = [x, y]

def recordedPointsCallback(data):
    global recordedPoints, dataLength, explorationStart
    tempPoints = Point()
    tempPoints.x = data.point.x
    tempPoints.y = data.point.y
    tempPoints.z = data.point.z
    recordedPoints.append(tempPoints)
    dataLength += 1
    if dataLength > 1 and explorationStart:
        explorationStart = False

def checkRosNodeList(robotNameList, assignerName, filterName):
    rosNodeList = rosnode.get_node_names()
    aliveListFilter = ['False' for iii in range(0, len(robotNameList))]
    aliveListAssign = ['False' for iii in range(0, len(robotNameList))]
    for qqqi in range(0,len(robotNameList)):
        filterNode    = False
        assignerNode  = False
        for qqqj in range(0, len(rosNodeList)):
            if rosNodeList[qqqj] == ('/' + robotNameList[qqqi] + filterName):
                filterNode = True
                break
        for qqqk in range(0, len(rosNodeList)):
            if rosNodeList[qqqk] == ('/' + robotNameList[qqqi] + assignerName):
                assignerNode = True
                break
        if filterNode:
            aliveListFilter[qqqi] = 'True'
        if assignerNode:
            aliveListAssign[qqqi] = 'True'
    outputFilterStr = ''
    outputAssignStr = ''
    for qqr in range(0, len(robotNameList)):
        outputFilterStr += robotNameList[qqr] + ':' + aliveListFilter[qqr]
        if qqr < (len(robotNameList) - 1):
            outputFilterStr += '  |  '
        outputAssignStr += robotNameList[qqr] + ':' + aliveListAssign[qqr]
        if qqr < (len(robotNameList) - 1):
            outputAssignStr += '  |  '
    return outputFilterStr, outputAssignStr

#############################################################
def node():
    global odom_list, recordedPoints, dataLength, explorationStart
    rospy.init_node('odom_tracking', anonymous=False)

    # define the rosparam
    global_frame      = rospy.get_param('~global_frame', 'map')   # the global frame topic going to subscribe to
    robot_frame       = rospy.get_param('~robot_frame' , 'base_footprint')        # the robot frame robot is tracking for
    name_prefix       = rospy.get_param('~name_prefix' , 'tb3')        # the robot frame robot is tracking for
    odom_topic        = rospy.get_param('~odom_topic' , 'Odom')       # odom topic for the node for subscription
    display_interval  = rospy.get_param('~display_interval' , 4.0)     # time interval for displayign the message to the user
    frequency         = rospy.get_param('~frequency', 10.0)   # frequency for deciding how frequency the ros node running in the background
    clickedPtsTopic   = rospy.get_param('~topicInput', '/clicked_point') # the number of the boundary point going to be created
    startSignal       = rospy.get_param('~startSignal', '/explore_start') # the number of the boundary point going to be created
    assignerName      = rospy.get_param('~assignerName', '_assigner')
    filterName        = rospy.get_param('~filterName', '_filter')
    #############################################################
    rate         = rospy.Rate(frequency)
    dataLength   = 0
    #############################################################
    startSignal             = rospy.Publisher(startSignal, Bool, queue_size=1)
    #############################################################
    rospy.Subscriber(clickedPtsTopic, PointStamped, recordedPointsCallback)
    #############################################################
    # discover the robots present on the network by scanning for their odom topics
    robots_list             = checkingAvailableRobot(name_prefix, [odom_topic])
    #############################################################
    listener_list = []
    for i in range(0, len(robots_list)):
        listener_list.append([])
    #############################################################
    subs = []
    print("###############--------- ROBOT LIST ----------###############")
    print(robots_list)
    print("###############-------------------------------###############")
    for i in range(0, len(robots_list)):
        # callback_args: 0 - number of robots, 1 - index of robot, 2 - listener, 3 - global_frame
        subs.append(rospy.Subscriber(robots_list[i] + "/odom", Odometry, \
            callback=odomCallback2, callback_args=[len(robots_list), i, listener_list[i], global_frame]))

    # while loop for displaying the odom message
    start_time        = rospy.get_rostime().secs
    nextTimeReport    = start_time + display_interval
    
    rospy.sleep(3.0)

    nextTimeReport2 = rospy.get_rostime().secs
    while dataLength < 1:
        if nextTimeReport2 <= rospy.get_rostime().secs:
            print("###### WAITING FOR USER INPUT TO START....")
            nextTimeReport2 = rospy.get_rostime().secs + display_interval
        pass
    
    start_time_explore      = rospy.get_rostime().secs
    explorationStart        = True
    first_time_Stop         = True
    rospy.loginfo('@@@@@ --- >>> the exploration starts at time: %.2f ' %(start_time_explore))
    lastAvgDistance         = 0.0

    while not rospy.is_shutdown():
        # now start performing the odom calculating for the data given the to the list of the robot.
        if explorationStart:
            if nextTimeReport <= rospy.get_rostime().secs:
                outputStr = ''
                if len(odom_list) > 0:
                    totalDistance = 0.0
                    for q in range(0, len(robots_list)):
                        formatted_float = "{:.2f}".format(odom_list[q]['distance'])
                        outputStr += robots_list[q] + ':' + formatted_float + 'm'
                        totalDistance += float(formatted_float)
                        if q != (len(robots_list) - 1):
                            outputStr += ' | '
                    nodeStatusFilter, nodeStatusAssign = checkRosNodeList(robots_list, assignerName = assignerName, filterName = filterName)
                    print('--------------+++++++++++++++++++++++++++++++++++++++++++++++++--------------')
                    print(">> DISTANCE FOR INDV ROBOT : " + outputStr)
                    print(">>     AVERAGE DISTANCE        :  %.4f m" %(totalDistance/float(len(robots_list))))
                    print(">>     INDV FILTER NODE STATUS :  %s"  %nodeStatusFilter)
                    print(">>     INDV ASSIGN NODE STATUS :  %s"  %nodeStatusAssign)
                    print(">>     CURRENT TIME            :  %.2f s         TIME ELAPSED : %.2f s  " %(rospy.get_rostime().secs, rospy.get_rostime().secs-start_time_explore))
                    print('--------------+++++++++++++++++++++++++++++++++++++++++++++++++--------------')
                    lastAvgDistance = totalDistance/float(len(robots_list))
                else:
                    print("Odom is empty???")
                nextTimeReport = rospy.get_rostime().secs + display_interval
        else:
            if first_time_Stop:
                # stop exploration if needed
                print("++  @@@@ ===  ===  ===  ===  ===  +++ +++ @@@@@@@@ +++ +++  ===  ===  ===  ===  ===  @@@@ ")
                rospy.loginfo('##--->>>>>>> EXPLORATION TERMINATE AT TIME   : %.3f s' %(rospy.get_rostime().secs))
                rospy.loginfo('##--->>>>>>> AVERAGE TRAVELED DISTANCE       : %.3f m' %(lastAvgDistance))
                rospy.loginfo('##--->>>>>>> EXPLORATION TIME ELAPSED        : %.3f s' %(rospy.get_rostime().secs-start_time_explore))
                print(" @@@@ ===  ===  ===  ===  ===  +++ +++ @@@@@@@@ +++ +++  ===  ===  ===  ===  ===  @@@@ ")
                first_time_Stop = False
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
 #############################################################