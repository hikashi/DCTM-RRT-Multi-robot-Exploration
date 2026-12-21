#!/usr/bin/env python3

#--------Include modules---------------
import rospy
import tf
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Header, Bool
from copy import copy
from numpy import array, round
from numpy.linalg import norm
from dctmrrt_exploration.msg import PointArray, invalidArray
from functions import informationGain,discount2,calcDynamicTimeThreshold, calculateLocationDistance, getHigestIndex, checkOwnTrajectory, getHigestIndexDistance, obtainSortedRevenueList
from robot import robot
from distributed_functions import checkingAvailableRobot, convertGlobalToLocalFrame, convertLocalToGlobalFrame, getNeighborPosition
from distributed_functions import distributedRP_Metric, calculateCentroidDistance, computeCostDistance
from relative_transform import getTransformedInvalidPoint, getTransformedDetectedPoint, calculateRobotPoseOrientationWRTFrontier

# Subscribers' callbacks------------------------------
mapData              = OccupancyGrid()
frontiers            = []
invalidFrontier      = []
sharedGoalNeighbour  = []
sharedPosition       = []
ownTrajectoryList    = []
trajectoryList       = []
idleStuckSignal      = False
startStopSignal      = True


def frontierCallBack(data):
	global frontiers
	frontiers=[]
	for point in data.points:
		frontiers.append(array([point.x,point.y]))

def mapCallBack(data):
	global mapData
	mapData=data

def startSignalCallBack(data):
	global startStopSignal
	startStopSignal=data.data

def sharedGoalCallback(data):
	global sharedGoalNeighbour, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name
	X, Y, Z, ownself = getTransformedDetectedPoint(data, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
	if len(sharedGoalNeighbour) == 0:
			sharedGoalNeighbour = [{'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z}]
	else:
			sharedGoalNeighbour.append({'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z})

def sharedPositionCallback(data):
	global sharedPosition, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name, trajectoryList
	X, Y, Z, ownself = getTransformedDetectedPoint(data, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name)
	if len(sharedPosition) == 0:
			sharedPosition = [{'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z}]
	else:
			sharedPosition.append({'robot': data.header.frame_id, 'timestamp':data.header.stamp, 'x':X, 'y':Y, 'z':Z})

		
	if len(trajectoryList) == 0:
		if robot_name == data.header.frame_id:
			trajectoryList = [{'point':array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id}]
	else:
		if robot_name == data.header.frame_id:
			distDifference = calculateLocationDistance(trajectoryList[-1]['point'], array([X, Y]))
			if distDifference > 0.5:
				trajectoryList.append({'point':array([X, Y]), 'time': rospy.get_rostime().secs, 'robot':data.header.frame_id})

# Node----------------------------------------------

def node():
	# global frontiers,mapData,globalmaps,invalidFrontier
	global frontiers,mapData,invalidFrontier, sharedGoalNeighbour, sharedPosition, idleStuckSignal, predefinedRobotList1, \
			predefinedRobotList2, initialRobotPose, initialLocalRobotPose, robot_name, trajectoryList, startStopSignal
	rospy.init_node('assigner_distributed', anonymous=False)
	
	# fetching all parameters
	map_topic                = rospy.get_param('~map_topic','/map')
	info_radius              = rospy.get_param('~info_radius',1.0)					#this can be smaller than the laser scanner range, >> smaller >>less computation time>> too small is not good, info gain won't be accurate
	info_multiplier          = rospy.get_param('~info_multiplier',3.0)		
	hysteresis_radius        = rospy.get_param('~hysteresis_radius',3.0)			#at least as much as the laser scanner range
	hysteresis_gain          = rospy.get_param('~hysteresis_gain',2.0)				#bigger than 1 (biase robot to continue exploring current region
	frontiers_topic          = rospy.get_param('~frontiers_topic','/filtered_points')	
	inv_points_topic         = rospy.get_param('~invalid_frontier','/invalid_points')	
	goal_pub_topic           = rospy.get_param('~goal_pub_topic', '/shared_goals')	
	odom_pub_topic           = rospy.get_param('~odom_pub_topic', '/shared_position')	
	time_per_meter           = rospy.get_param('~time_per_meter',12.0)
	message_time_interval    = rospy.get_param('~message_time_interval',1.0)
	robot_name               = rospy.get_param('~robot_name', "robot1")
	delay_after_assignment   = rospy.get_param('~delay_after_assignment',1.3)
	distance_measure_thres  = rospy.get_param('~distance_measure_thres',1.0)
	invalid_distance         = rospy.get_param('~invalid_distance',0.05)
	rp_metric_distance       = rospy.get_param('~rp_metric_distance',10.0)
	non_interrupt_time       = rospy.get_param('~non_interrupt_time', 4.7)
	start_delay              = rospy.get_param('~start_delay',0.7)
	rateHz                   = rospy.get_param('~rate',50)
	debugFlag1               = rospy.get_param('~debugFlag1',False)
	debugFlag2               = rospy.get_param('~debugFlag2',False)
	namespace_prefix         = rospy.get_param('~namespace_prefix', 'tb3')
	sharedInfoRate           = rospy.get_param('~sharedInfoRate',1.0)
	keepTimePosGoal          = rospy.get_param('~keepTimePosGoal', 20.0)
	# services for the robot
	global_frame             = rospy.get_param('~global_frame', 'map')
	plan_service             = rospy.get_param('~plan_service', '/move_base_node/NavfnROS/make_plan')
	base_link                = rospy.get_param('~base_link', 'base_link')
	move_base_service        = rospy.get_param('~move_base_service', '/move_base')
	costFunctionMode         = rospy.get_param('~costFunctionMode', 'revised')   # nearest, original, revised
	lambdaThreeValue         = rospy.get_param('~lambdaThreeValue', 0.2)

	startSignalTopic 	    	 = rospy.get_param('~startSignalTopic', '/explore_start') # start stop signal for the robot
	idle_stuck_topic         = rospy.get_param('~idle_stuck_topic', robot_name + '/idleStuckTopic')
	idleStuckTimeThreshold   = rospy.get_param('~idleStuckTimeThreshold', -20.0)
	disableIdleStuckTime     = rospy.get_param('~disableIdleStuckTime', 30.0)
	disableInvalidStart      = rospy.get_param('~disableInvalidStart', 40.0)
	trajectoryHistoryDuration = rospy.get_param('~trajectoryHistoryDuration', 300.0)
	laserScanRange          = rospy.get_param('~laserScanRange', 3.5)
	initialRobotPosition    = rospy.get_param('~initialRobotPosition', "tb3_0:0.01,0.02,0.03;tb3_2:0.01,0.02,0.03")
	initialLocalRobotPos    = rospy.get_param('~initialLocalRobotPos', "tb3_0:0.01,0.02,0.03;tb3_2:0.01,0.02,0.03")

#-------------------------------------------
	predefinedRobotList1  = []
	predefinedRobotList2  = []
	initialRobotPose      = []
	initialLocalRobotPose = []
#-------------------------------------------
	rate = rospy.Rate(rateHz)
#-------------------------------------------
	rospy.Subscriber(map_topic, OccupancyGrid, mapCallBack)
	rospy.Subscriber(frontiers_topic, PointArray, frontierCallBack)
	rospy.Subscriber(goal_pub_topic, PointStamped, sharedGoalCallback)
	rospy.Subscriber(odom_pub_topic, PointStamped, sharedPositionCallback)
	rospy.Subscriber(startSignalTopic, Bool, startSignalCallBack)
#---------------------------------------------------------------------------------------------------------------
	invPub         = rospy.Publisher(inv_points_topic, invalidArray, queue_size=10)
	sharedGoalPub  = rospy.Publisher(goal_pub_topic, PointStamped, queue_size=10)
	idle_stuck     = rospy.Publisher(idle_stuck_topic, Bool, queue_size=1)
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
	start_time = rospy.get_rostime().secs
	robot_assigned_goal = {}

	#wait if map is not received yet
	while (len(mapData.data)<1):
		rospy.sleep(0.1)
		pass

	rospy.loginfo('working on initializing robot  :' + robot_name)
	robot_ind = robot(name=robot_name,move_base_service=move_base_service,plan_service=plan_service,global_frame=global_frame,base_link=base_link)


	rospy.loginfo('setting initial position for robot: %s' %(robot_name))	
	position0, rot0 = robot_ind.getPosition(quad=True)

	robot_ind.sendGoal(point=position0, quadData=rot0)
	robot_assigned_goal = {'robot_id':robot_name, 'goal':robot_ind.getPosition(), 'startLoc':robot_ind.getPosition(),
		'time_start':start_time, 'valid':True, 'time_thres':-1, 'lastgoal':robot_ind.getPosition()}
	
	converted_x23 = robot_ind.getPosition()[0]
	converted_y23 = robot_ind.getPosition()[1]
	goalPublished23 = PointStamped()
	goalPublished23.header.frame_id = robot_name
	goalPublished23.header.stamp    = rospy.get_rostime()
	goalPublished23.point.x         = converted_x23 # need to perform transform
	goalPublished23.point.y         = converted_y23
	goalPublished23.point.z         = 0
	sharedGoalPub.publish(goalPublished23)

# wait if no frontier is received yet 
	while len(frontiers)<1:
		rospy.sleep(0.1)
		pass
	centroids=copy(frontiers)	
	

# ------------------------------------------------------------------------

#-------------------------------------------------------------------------
#---------------------     Main   Loop     -------------------------------
#-------------------------------------------------------------------------  sharedInfoRate
	currentGoalRevenue    = 0.0
	temp_inv_array        = []
	robot_goal_cancel     = []
	next_assign_time      = rospy.get_rostime().secs
	next_time_interval    = rospy.get_rostime().secs
	next_share_time       = rospy.get_rostime().secs
	idleStuckLastTrigger  = rospy.get_rostime().secs
	start_assigner_time   = rospy.get_rostime().secs 
	start_Disable_Invalid = rospy.get_rostime().secs + disableInvalidStart
	time_interval_due     = False
	shared_interval_due   = False
	assigner_start        = False
	firstGoalAssignment   = True   # True
	firstTimeStop         = True
	idleStuckRecoveryFlag = False
	nearestDistanceThres  = 30.0
	safeDistDiff          = distance_measure_thres
	lastDisplayData       = rospy.get_rostime().secs

	while not rospy.is_shutdown():
		if startStopSignal:
			#-------------------------------------------------------------------------            
			now = rospy.Time.now()
			# update the list of the files
			sharedGoalNeighbour = [item for item in sharedGoalNeighbour if item['timestamp'] > (now - rospy.Duration(keepTimePosGoal))]
			sharedPosition      = [item for item in sharedPosition if item['timestamp'] > (now - rospy.Duration(keepTimePosGoal))]
			#-------------------------------------------------------------------------      
			robots_list          = checkingAvailableRobot(namespace_prefix, [frontiers_topic])
			valid_robot_list     = []
			valid_goal_list      = []
			for neighbour_robot1 in robots_list:  			
				if debugFlag2:
					print(neighbour_robot1)
				output = getNeighborPosition(neighbour_robot1, sharedGoalNeighbour)
				if output[0]:
						
					valid_robot_list.append(neighbour_robot1)
					valid_goal_list.append([output[1], output[2]])
				else:
					if debugFlag1:
						print("robot %s - unable to retrieve the data" %(neighbour_robot1))
					if debugFlag2:
						print('+++++++++++++++++++++++++++++++++++++++++++++++++++++')
						print(valid_robot_list)
						print([output[1], output[2]])
						print('+++++++++++++++++++++++++++++++++++++++++++++++++++++')
			#-------------------------------------------------------------------------    
			valid_robot_pos_list    = []
			valid_position_list     = []
			for neighbour_robot2 in robots_list:
				if neighbour_robot2 != robot_name:
					output = getNeighborPosition(neighbour_robot2, sharedPosition)
					if output[0]:
						valid_robot_pos_list.append(neighbour_robot2)
						valid_position_list.append([output[1], output[2]])
					else:
						if debugFlag1:
							print("robot %s - unable to retrieve the data" %(neighbour_robot2))
						if debugFlag2:
							print('+++++++++++++++++++++++++++++++++++++++++++++++++++++')
							print(valid_robot_list)
							print([output[1], output[2]])
							print('+++++++++++++++++++++++++++++++++++++++++++++++++++++')
			#-------------------------------------------------------------------------			
			if next_share_time <= rospy.get_rostime().secs:
				shared_interval_due = True
				next_share_time  =  rospy.get_rostime().secs + sharedInfoRate

			if next_time_interval <= rospy.get_rostime().secs:
				time_interval_due = True
				next_time_interval = rospy.get_rostime().secs + message_time_interval

			if (start_assigner_time + start_delay) >= rospy.get_rostime().secs and not assigner_start:
				assigner_start = True

			if (start_assigner_time + (disableIdleStuckTime/2.0)) >= rospy.get_rostime().secs and firstGoalAssignment:
				firstGoalAssignment  = False

			if idleStuckRecoveryFlag and ((rospy.get_rostime().secs - idleStuckLastTrigger) >= (disableIdleStuckTime*2.0)):
				idleStuckRecoveryFlag = False
				safeDistDiff  = distance_measure_thres   # back to the more higher safety distance
			else:
				safeDistDiff = 0.2
				
			#-------------------------------------------------------------------------		
			# NOW DISPLAY THE NEIGHBOUR LIST
			if time_interval_due:
				print("[GENERAL INFO] Robot %s has connection to %d neighbouring robots: %s" %(robot_name, len(valid_robot_pos_list), valid_robot_pos_list))
			#-------------------------------------------------------------------------	
			expired_time = rospy.get_rostime().secs - trajectoryHistoryDuration
			if expired_time < 0:
				expired_time = 0.0
			trajectoryList = [i for i in trajectoryList if (i['time'] > expired_time)]
			#-------------------------------------------------------------------------	
			if start_delay <= 0.0 or assigner_start:	

				centroids=copy(frontiers)
				#-------------------------------------------------------------------------	
				invalid_goal_array = invalidArray()
				invalid_goal_array.robot_id = robot_name
				invalid_goal_array.points   = []
				

				for iz in range(0,len(invalidFrontier)):
					tempPoint = Point()
					tempPoint.z = 0.0
					tempPoint.x = invalidFrontier[iz][0]
					tempPoint.y = invalidFrontier[iz][1]
					invalid_goal_array.points.append(copy(tempPoint))
				#-------------------------------------------------------------------------
				# check for the status of the movebase 	
				movebase_status  = robot_ind.get_movebase_status()				
				currTime2         = rospy.get_rostime().secs	
				if movebase_status > 4 and robot_assigned_goal['time_thres'] != -1:
					currTime3 = rospy.get_rostime().secs
					if (robot_ind.getGoalStartTime()[-1] + non_interrupt_time) > rospy.get_rostime().secs:
					# marks point as invalid
						distance = calculateLocationDistance(robot_ind.getPosition(), robot_assigned_goal['goal'])
						robot_assigned_goal['lastgoal']   = robot_assigned_goal['goal']
						robot_assigned_goal['goal']       = robot_ind.getPosition()
						robot_assigned_goal['time_start'] = rospy.get_rostime().secs
						robot_assigned_goal['startLoc']   = robot_ind.getPosition()
						robot_assigned_goal['time_thres'] = -1
						# cancel goal
						rospy.loginfo("\n [GOAL INFO] Robot " + robot_name + " give up goal: [" + str(round(robot_assigned_goal['goal'][0],2)) + "," + str(round(robot_assigned_goal['goal'][0],2))  + "]"
						+ " at time: "  + str(currTime3) + " sec  -- distance: " + str(round(distance,4)) + " -- robot path planning failed \n")
						robot_ind.cancelGoal(noQuadFlag=True)
						robot_goal_cancel.append(robot_name)	
				#-------------------------------------------------------------------------			
				#Get information gain for each frontier point
				infoGain=[]
				for ip in range(0,len(centroids)):
					infoGain.append(informationGain(mapData,[centroids[ip][0],centroids[ip][1]],info_radius*0.5)*info_multiplier)
					#------------------------------------------------------------------------- 
					#get dicount and update informationGain
				infoGain = discount2(mapData,robot_assigned_goal['lastgoal'],centroids,infoGain,info_radius)
				#-------------------------------------------------------------------------            
				revenue_record   = []
				centroid_record  = []
				# get robot position and goals
				if debugFlag2:
					startTime = rospy.get_rostime().secs
				''' if the robot within the proximity and broadcast their potential position / pose'''
				robots_position, rot5 = robot_ind.getPosition(quad=True)
				robots_goals          = robot_assigned_goal['goal']
				timeRemainingCheck	  = (robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - rospy.get_rostime().secs


				if debugFlag2:
					print(" Robot %s goal and position queried used time: %fs" %(robot_name,rospy.get_rostime().secs-startTime))
					print('------------------++++++++++++++++++++------------------')
					print(' Total Len of the shared goal: %d    shared position: %d' %(len(sharedGoalNeighbour), len(sharedPosition)))
					print('------------------++++++++++++++++++++------------------')
				#-------------------------------------------------------------------------               
				if debugFlag1:
					startTime = rospy.get_rostime().secs

				for ip in range(0,len(centroids)):
					# calculate the cost for the robot
					cost = norm(robots_position-centroids[ip])
					# calculate the previous trajectory
					inPastTraj = checkOwnTrajectory(trajectoryList, centroids[ip], robots_position, laserScanRange*1.0)
					# calculate the information gain
					information_gain = infoGain[ip]

					if robot_ind.getState() == 1:
						if norm(robots_goals-centroids[ip])<=hysteresis_radius:
							information_gain = informationGain(mapData,[centroids[ip][0],centroids[ip][1]],info_radius)*hysteresis_gain
					if cost <= hysteresis_radius:
						information_gain *= hysteresis_gain


					# relative distance metric need to input into here
					rp_metric     = distributedRP_Metric(centroids[ip], valid_position_list, robots_position, rp_metric_distance)
					# angleMetric   = calculateRobotPoseOrientationWRTFrontier(robotCurrentPose, centroids[ip]) / 3.142
					
					if information_gain >= 0.0:
						information_gain = information_gain * (rp_metric) 
					else:
						information_gain = information_gain / (rp_metric)
					
					# revenue = information gain minus travel cost; each frontier is ranked on this to pick the robot's next goal
					if costFunctionMode == 'revised':
						dist_cost = 0.01
						if timeRemainingCheck >= 0.0:
							dist_cost = (computeCostDistance(cost, hysteresis_radius, (hysteresis_gain * lambdaThreeValue)) / inPastTraj )
						else:
							dist_cost = cost
						revenue = (information_gain) - dist_cost
						if inPastTraj >= 0.70 and revenue < 0.001:
							revenue = information_gain * inPastTraj
						
					elif costFunctionMode == 'original':
						revenue = (information_gain) - cost
					elif costFunctionMode == 'nearest':
						if cost >= nearestDistanceThres:
							cost = nearestDistanceThres
						revenue = nearestDistanceThres - cost
					# checking the revenue whether it is positive or negative
					if revenue <= 0.001:
						revenue_record.append(0.001)
					else:
						revenue_record.append(round(revenue,3)) 
					# now working on the centroid distance between the ppoins
					centroid_record.append(centroids[ip])

				
				if debugFlag2:
					outputStrStat = ''
					revenue_formatted_list = (['%.2f' % elem1 for elem1 in revenue_record])
					centroid_formatted_list = ([['%.2f' %list(elem2)[0], '%.2f' %list(elem2)[1]] for elem2 in centroid_record])
					for ihj in range(0, len(centroid_record)):
						outputStrStat = outputStrStat + str(centroid_formatted_list[ihj]) + ':' + str(revenue_formatted_list[ihj])
						if ihj + 1 < len(centroid_record):
							outputStrStat = outputStrStat + ','
					# print("====ROBOT: %s  REVENUE: %s " %(robot_name, revenue_record))
					print("====ROBOT: %s  CENTROID-REVENUE: %s " %(robot_name, outputStrStat))
					print("Robot %s revenue and centroid calculated used %fs" %(robot_name,rospy.get_rostime().secs-startTime))

				#-------------------------------------------------------------------------	
				if time_interval_due:
					if debugFlag1:
						if (robot_ind.getState()!=1):
							rospy.loginfo(str(robot_name) + "is free for assigning goal.")


					if robot_ind.getState()==1:
						timeRemaining	 = (robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - rospy.get_rostime().secs
						rospy.loginfo("[IDLE] robot " + robot_name + " - last goal:" + str(robot_assigned_goal['lastgoal']) +  "(revenue:"  + str(round(currentGoalRevenue,2))+ ")  remaining time: " + str(float(timeRemaining)) + "s  --- STATE: " + str(robot_ind.getState()))
					else:
						timeRemaining	 = (robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - rospy.get_rostime().secs
						rospy.loginfo("[@BUSY] robot " + robot_name + " working on goal:" + str(robot_assigned_goal['goal'])  + "(revenue:"  + str(round(currentGoalRevenue,2))+ ")"\
						+ " -remaining time: " + str(float(timeRemaining)) + "s" + " -- STATE: " + str(robot_ind.getState()))
				#-------------------------------------------------------------------------
				# check for the time remaining and robot state (check if stucked for too long)
				currTime         = rospy.get_rostime().secs	
				timeRemaining11	 = (robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - currTime
				# if timeRemaining11 < 0.0:
				# 	print(" @@@@@@@@@@@@@@ROBOT: %s  time remaining: %.2fs    firstGoalAssignment: %s   idleStuckRecoveryFlag: %s "  %(robot_name, timeRemaining, int(firstGoalAssignment), int(idleStuckRecoveryFlag)))
				if (timeRemaining11 < (idleStuckTimeThreshold)) and not firstGoalAssignment and not idleStuckRecoveryFlag:
					idleStuckSignal = True
					stuckSignal_msg = Bool()
					stuckSignal_msg.data = idleStuckSignal
					startTime2 = rospy.get_rostime().secs

					while(rospy.get_rostime().secs < (startTime2 + 2.0)):
						idle_stuck.publish(stuckSignal_msg)
						
					idleStuckSignal = False
					stuckSignal_msg = Bool()
					stuckSignal_msg.data = idleStuckSignal
					idle_stuck.publish(stuckSignal_msg)
					idleStuckRecoveryFlag = True
					idleStuckLastTrigger  = rospy.get_rostime().secs

				#-------------------------------------------------------------------------	
				# now start computing the custom list of centroid and sorted accordingly.
				position1, rot1    = robot_ind.getPosition(quad=True)
				sortedRevenueList  = obtainSortedRevenueList(revenue_record, centroid_record, position1, rot1)
				# print(sortedRevenueList)
				#-------------------------------------------------------------------------	
				if (len(sortedRevenueList)>0):
					goal_repeated   = False
					if rospy.get_rostime().secs >= next_assign_time or timeRemaining11 < 0.0:
						'''
						the idea here allocate retry function for each of the next highest revenue frontier.
						for Available robot, there will be no condition imposed to allocate the revenue when compared to the Busy robot.
						For busy robot, the condition imposed will be based on three metrics - revenue, distance, time.
						'''
						notAssign    = True
						attempt      = 0
						start        = rospy.get_rostime().secs
						skipAssign   = False
						# condition setting up here:
						if debugFlag2:
							print("robot name: %s   state: %d" %(robot_name,robot_ind.getState()))
						
						if robot_ind.getState() != 1:
							# if timeRemaining11 > 0.0  or robot_ind.getState() !=1 or not idleStuckRecoveryFlag or currentGoalRevenue >= 0.1:
							if timeRemaining11 > (idleStuckTimeThreshold/4.0)  or not idleStuckRecoveryFlag or currentGoalRevenue >= 0.1:
								goalDistance = calculateLocationDistance(robot_ind.getPosition(), robot_assigned_goal['goal'])
								if goalDistance >= (hysteresis_radius):
								# if goalDistance >= (hysteresis_radius ) and goalDistance <= (rp_metric_distance*1.5):
									skipAssign = True
									if debugFlag1:
										print("\n ======== --- Robot %s skip the goal assignment!  Distance to goal: %fm" %(robot_name, goalDistance))
						timeElapsed = rospy.get_rostime().secs - robot_assigned_goal['time_start']
						if timeElapsed < non_interrupt_time:
							# cond_busyNear = False  	
							skipAssign = True
							if debugFlag1:
								print("\n ======== --- Robot %s skip the goal assignment!  non interrupt time: %.2fs" %(robot_name, (non_interrupt_time - timeElapsed)))
						# if skipAssign:
						# 	print("!!!!  ROBOT %s SKIPED GOAL !!!" %(robot_name))
						if not skipAssign:
							# distance_measure_thres = 0.01
							# distance_measure_thres = 0.5
							attempt_hardcore = False
							# initialize for the next step
							while notAssign and attempt < len(sortedRevenueList):
								if attempt > int(len(sortedRevenueList)/2) and len(sortedRevenueList) > 3:
									attempt_hardcore  = True

								robot_dist_centroid    = calculateLocationDistance(robot_ind.getPosition(), sortedRevenueList[attempt]["frontier"])
								goal_dist_centroid     = calculateLocationDistance(robot_assigned_goal['goal'], sortedRevenueList[attempt]["frontier"])
								if len(sortedRevenueList) > 1:
									# condition for the general robot	 and reset the condition as needed
									cond_goal          = True
									cond_historyOwn    = True
									cond_historyOther  = True 
									cond_distFar       = True
									cond_busyNear      = True
									# -----------------------------------------------------------------------------------------------------------------------------------
									for xi in range(0, len(invalidFrontier)):
										# robot_dist   = calculateLocationDistance(robot_ind.getPosition(), invalidFrontier[xi])
										invalid_dist = calculateLocationDistance(sortedRevenueList[attempt]["frontier"], invalidFrontier[xi])
										# if invalid_dist <= safeDistDiff and robot_dist > safeDistDiff:
										if invalid_dist <= safeDistDiff:
											cond_goal = False
											if debugFlag1:
												print(">> invalid goal detected. distance: %.3f" %(calculateLocationDistance(sortedRevenueList[attempt]["frontier"], invalidFrontier[xi])))
											break	
									
									if timeRemaining11 > (idleStuckTimeThreshold/4.0):  # if the time allows
										# -----------------------------------------------------------------------------------------------------------------------------------
										# check if history appear in other robot history
										history = robot_ind.getGoalHistory()
										# if robot_assigned_goal['time_thres'] > 0:
											# remainingTime = ((robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - rospy.get_rostime().secs) 
											# if remainingTime < ((robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres'])-non_interrupt_time):
										for xh in range(0, len(history)):
											distance_apart1 = calculateLocationDistance(sortedRevenueList[attempt]["frontier"], history[xh])
											# if distance_apart1 <= safeDistDiff and robot_dist_centroid > (hysteresis_gain / 3.0):
											if distance_apart1 <= safeDistDiff:
												cond_historyOwn = False
												if debugFlag1:
													print('history repeat the same goal assignment in robot %s history' %(robot_name))
												break
										for jqj in range(0, len(valid_goal_list)):
											# robot_dist_goal = calculateLocationDistance(robot_ind.getPosition(), valid_goal_list[jqj]) 
											distance_apart2  = calculateLocationDistance(sortedRevenueList[attempt]["frontier"], valid_goal_list[jqj])
										# for jqj in range(0, len(valid_position_list)):
											# if distance_apart2 <= safeDistDiff and robot_dist_centroid > (hysteresis_radius * 2.0):
											if distance_apart2 <= safeDistDiff:
												cond_historyOther = False
												break
											# if distance_apart <= (info_radius * 0.5):
												# 	cond_history = False
												# 	break
										# -----------------------------------------------------------------------------------------------------------------------------------
										# check if long distance
										if not idleStuckRecoveryFlag or attempt_hardcore:
											# if robot_dist_centroid > rp_metric_distance:
											if robot_dist_centroid > (hysteresis_radius* 4.5):
												cond_distFar = False
										else:
											if goal_dist_centroid > (hysteresis_radius * 2.5):
												cond_distFar = False

										# -----------------------------------------------------------------------------------------------------------------------------------
										# check if the robot is near or can be interrupted? (depends on the non_interrupt_time variable)
										if attempt_hardcore and idleStuckRecoveryFlag:
											distanceWeight = 8.0
										elif attempt_hardcore and not idleStuckRecoveryFlag:
											distanceWeight = 4.0
										elif idleStuckRecoveryFlag and not attempt_hardcore:
											distanceWeight = 6.0
										else:
											distanceWeight = 2.5
										
										if goal_dist_centroid >= (hysteresis_radius*distanceWeight):
											cond_busyNear = False										
									# -----------------------------------------------------------------------------------------------------------------------------------
									# checking the condition for the goal assignment 
									if cond_historyOwn and cond_historyOther and cond_goal and cond_distFar and cond_busyNear and sortedRevenueList[attempt]["revenue"] > 0.001:
										# position1, rot1 = robot_ind.getPosition(quad=True)
										robot_ind.sendGoal(point=sortedRevenueList[attempt]["frontier"], quadData=rot1)
										firstGoalAssignment = False
										robot_ind.setGoalHistory(sortedRevenueList[attempt]["frontier"])	
										robot_ind.setGoalStartTime(rospy.get_rostime().secs)	
										robot_assigned_goal['lastgoal']   = robot_assigned_goal['goal'].copy()
										robot_assigned_goal['goal']       = sortedRevenueList[attempt]["frontier"]
										robot_assigned_goal['startLoc']   = position1
										robot_assigned_goal['time_start'] = rospy.get_rostime().secs
										robot_assigned_goal['time_thres'] = calcDynamicTimeThreshold(robot_ind.getPosition(), sortedRevenueList[attempt]["frontier"], time_per_meter)
										currentGoalRevenue                = sortedRevenueList[attempt]["revenue"]
										print("!!!! ROBOT: " + robot_name + " HAS BEEN ASSIGNED TO "+str(sortedRevenueList[attempt]["frontier"]) + "(REVENUE:" +str(round(sortedRevenueList[attempt]["revenue"],2))+ "),"	\
										" MISSION START AT " + str(robot_assigned_goal['time_start']) + "s >>> DURATION: " + str(int(robot_assigned_goal['time_thres'])) + "s !!!!") 
										notAssign        = False
										distance_apart4 = calculateLocationDistance(sortedRevenueList[attempt]["frontier"], position1)
										if distance_apart4 > hysteresis_radius:
											rospy.sleep(delay_after_assignment/2.0)
										else:
											rospy.sleep(delay_after_assignment)
									# -----------------------------------------------------------------------------------------------------------------------------------
									else:
										# if not assigned
										# if sortedRevenueList[attempt]["revenue"] == 0.001:
										# 	print(sortedRevenueList)
										if debugFlag2:
											print("======== Robot: %s attempt no %d to assign goal ==========" %(robot_name, attempt))
									# now check the goal and others.
									if not (cond_historyOther ) and cond_goal and not notAssign:
										faultyGoal      = sortedRevenueList[attempt]["frontier"]
										faultyRevenue   = sortedRevenueList[attempt]["revenue"]
										repeatInvalid = False
										distance = calculateLocationDistance(robot_ind.getPosition(), robot_assigned_goal['goal'])
										for ie in range(0,len(invalidFrontier)):
											if calculateLocationDistance(invalidFrontier[ie], robot_assigned_goal['goal']) < 0.01:
												repeatInvalid = True
										if repeatInvalid == False and rospy.get_rostime().secs > start_Disable_Invalid:
											tempInvGoal = Point()
											tempInvGoal.x = robot_assigned_goal['goal'][0]				
											tempInvGoal.y = robot_assigned_goal['goal'][1]	
											tempInvGoal.z = 0.0	
											# if the distance is very far then do not publish as invalid point, mostly cant reach goal within the given time limit 
											invalid_goal_array.points.append(copy(tempInvGoal))
											invalidFrontier.append(robot_assigned_goal['goal'])		
											temp_inv_array.append(robot_assigned_goal['goal'])
										################## cancel goal if repeated ########################
										if debugFlag1:
											print('Robot: %d assigned goal is repeated in the history' %(sortedRevenueList[attempt]["frontier"]))
										robot_assigned_goal['lastgoal']   = faultyGoal
										# robot_assigned_goal['goal']       = robot_ind.getPosition()
										robot_assigned_goal['goal']       = faultyGoal
										robot_assigned_goal['time_start'] = rospy.get_rostime().secs
										robot_assigned_goal['startLoc']   = robot_ind.getPosition()
										robot_assigned_goal['time_thres'] = -1
										currentGoalRevenue                = faultyRevenue
										# cancel goal
										rospy.loginfo("\n [GOAL INFO] Robot " + robot_name + " give up goal: " + str(robot_assigned_goal['goal']) +"(revenue:" + str(round(currentGoalRevenue,2)) + ")" \
										+ " at time: "  + str(int(currTime)) + " sec  -- distance: " + str(distance) + " -- goal repeated \n")
										robot_ind.cancelGoal(noQuadFlag=True)
										robot_goal_cancel.append(robot_name)
										rospy.sleep(delay_after_assignment/3.0)

								# update the attempt
								attempt = attempt + 1
							# print("[GOAL ATTEMPT] ROBOT %s   COND1-%s   COND2-%s   COND3-%s   COND4-%s   COND5-%s" %(robot_name, cond_goal, cond_historyOwn, cond_historyOther, cond_distFar, cond_busyNear))
							# print("[GOAL ATTEMPT] ROBOT %s   CENTROID LENGTH: %d   NOT SKIP - %s   NOT ASSIGN - %s   ATTEMPT - %d" %(robot_name, len(centroid_record), str(skipAssign), str(notAssign), attempt))
							if debugFlag1:
								print('    Assignment of goal for robot %s used %.6f seconds \n' %(robot_name, (rospy.get_rostime().secs-start)))


							# check whether there is invalid goal or history after numerous attempt
							# if not (cond_historyOwn or cond_historyOther) and cond_goal:
							
						# add delay time after assigning robot to the location
						next_assign_time = rospy.get_rostime().secs + delay_after_assignment
				else:
					if lastDisplayData != rospy.get_rostime().secs:
						print("[GOAL INFO] ROBOT %s  - NO CENTROID RECORD TO ASSIGN: %d   FROM %d  NEXT ASSIGN: %.2f  CURRENT: %.2f" %(robot_name, len(sortedRevenueList), len(centroids), next_assign_time, rospy.get_rostime().secs))	
						lastDisplayData = rospy.get_rostime().secs
				#-------------------------------------------------------------------------	
				# check if the robot assignment time out.
				currTime = rospy.get_rostime().secs
				if robot_assigned_goal['time_thres'] != -1 and not firstGoalAssignment:
					if (((robot_assigned_goal['time_start'] + robot_assigned_goal['time_thres']) - currTime) <= 0.0):
						# for for repeated invalid frontier
						repeatInvalid = False
						distance = calculateLocationDistance(robot_ind.getPosition(), robot_assigned_goal['goal'])
						for ie in range(0,len(invalidFrontier)):
							if calculateLocationDistance(invalidFrontier[ie], robot_assigned_goal['goal']) < 0.01:
								repeatInvalid = True
						if repeatInvalid == False:
							tempInvGoal = Point()
							tempInvGoal.x = robot_assigned_goal['goal'][0]
							tempInvGoal.y = robot_assigned_goal['goal'][1]
							tempInvGoal.z = 0.0

							# if the distance is very far then do not publish as invalid point, mostly cant reach goal within the given time limit start_Disable_Invalid = rospy.get_rostime().secs 
							if distance <= invalid_distance and rospy.get_rostime().secs > start_Disable_Invalid:
								invalid_goal_array.points.append(copy(tempInvGoal))
								invalidFrontier.append(robot_assigned_goal['goal'])
								temp_inv_array.append(robot_assigned_goal['goal'])

						# need to reset the assigned tasks to the robot
						robot_assigned_goal['lastgoal']   = robot_assigned_goal['goal'].copy()
						robot_assigned_goal['goal']       = robot_ind.getPosition()
						robot_assigned_goal['time_start'] = rospy.get_rostime().secs
						robot_assigned_goal['startLoc']   = robot_ind.getPosition()
						robot_assigned_goal['time_thres'] = -1
						# cancel goal
						rospy.loginfo("[GOAL INFO] Robot " + robot_name + " GIVE UP GOAL: " + str(robot_assigned_goal['goal']) + "(revenue:" + str(round(currentGoalRevenue,2)) + ")" \
						+ " at time: "  + str(currTime) + " sec  -- distance: " + str(distance) + " -- goal repeated")
						robot_ind.cancelGoal(noQuadFlag=True)
						robot_goal_cancel.append(robot_name)

				#-------------------------------------------------------------------------
			if shared_interval_due:
				
				# CALCULATE THE DISTANCE AND THEN PUBLISH THE LOCATION OF THE MAP
				if norm(robot_ind.getPosition() - robot_assigned_goal['goal']) < (hysteresis_radius / 2.0):
					# converted_x2, converted_y2 = convertGlobalToLocalFrame(tf_listener, global_frame,'/'+robot_name+'/'+base_link, robot_assigned_goal['goal'])
					converted_x2 = robot_assigned_goal['goal'][0]
					converted_y2 = robot_assigned_goal['goal'][1]
					# print("robot: %s  ---> [%f, %f]" %(robot_name, converted_x2, converted_y2))
					goalPublished = PointStamped()
					goalPublished.header.frame_id = robot_name
					goalPublished.header.stamp    = rospy.get_rostime()
					goalPublished.point.x         = converted_x2 # need to perform transform
					goalPublished.point.y         = converted_y2
					goalPublished.point.z         = 0
					sharedGoalPub.publish(goalPublished)

				#-------------------------------------------------------------------------
			# publish invalid location for the points
			try:
				invPub.publish(invalid_goal_array)
			except:
				print("----- Robot: %s has encountered invalid index error publishing" %(robot_name))
				continue

			time_interval_due   = False
			shared_interval_due = False
		else:
			# stop the robot if it is the first time stop
			if firstTimeStop:
				# stop robot
				rospy.loginfo("####[!!!] Robot: " + robot_name + " cancel goal: " + str(robot_assigned_goal['goal']) + " and stop at time: "  + str(rospy.get_rostime().secs) + "sec")
				robot_ind.cancelGoal(noQuadFlag=True)
				robot_goal_cancel.append(robot_name)
				firstTimeStop = False
			rospy.sleep(1.0)
		#------------------------------------------------------------------------- 
		rate.sleep()
		#-------------------------------------------------------------------------
if __name__ == '__main__':
    try:
        node()
    except rospy.ROSInterruptException:
        pass
 
