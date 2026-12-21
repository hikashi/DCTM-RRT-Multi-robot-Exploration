#!/usr/bin/env python3
'''
This function aims to address the issue of the detecting topics and some other updating function requires for the function
list of the library used is shown below.
'''
#---------------------------------------------------------------------------------------------------------------
import re
import rospy
import tf
import time
from numpy import floor, array
from geometry_msgs.msg import PointStamped, PoseStamped
from functions import calculateLocationDistance, gridValueMergedMap, squareAreaCheck
from dctmrrt_exploration.msg import GoalList
from numpy.linalg import norm

#---------------------------------------------------------------------------------------------------------------
def checkingAvailableRobot(name_prefix, filterTopicList=[]):
  '''
  this function checks the available robot for communication and get the robot that has the predefined prefix.
  one thing to add into the working mechanism is the filter topic function as some is not added as prefix but rather concate of prefix and topic name.
  maybe need to include multiple prefix to address for different robot namespace.
  '''
  # pulls the topic
  topic_namelist = rospy.get_published_topics()
  # now working on the name list returned by the get_published_topics
  robot_name_pattern = re.compile(re.escape(name_prefix) + r'\d+')
  robot_list = []
  for topic in topic_namelist:
    for filteredTopic in filterTopicList:
      # only treat the topic as evidence of a robot if it actually carries the
      # per-robot indicator topic (e.g. ".../odom", ".../frontiers"), whether
      # namespaced ("/robot1/odom") or concatenated ("/robot1_frontiers")
      if filteredTopic in topic[0]:
        match = robot_name_pattern.search(topic[0])
        if match and match.group(0) not in robot_list:
          robot_list.append(match.group(0))
  return robot_list
  
#---------------------------------------------------------------------------------------------------------------
def getNeighborPosition(namelist, sharedInformation, tfLisn=None, robotFrame=None):
  '''
  this functions aim to generate the latest information for the robot list.
  so far the data structure is defined like this depending on the situation
  '''
  # extract the data based on the namelist
  tempData = []
  for i in range(0, len(sharedInformation)):
    if sharedInformation[i]['robot'] == namelist:
      tempData.append({'timestamp':sharedInformation[i]['timestamp'].to_sec(), 'frame_id':sharedInformation[i]['robot'],\
        'x':sharedInformation[i]['x'], 'y':sharedInformation[i]['y'], 'z':sharedInformation[i]['z']})
  # now perform sorting on the data and extract the latest data
  newlist = sorted(tempData, key=lambda d: d['timestamp']) 
  # after that perform the extraction of the latest info.
  validity = False
  if len(newlist) > 0:
    validity = True
    if tfLisn is None:
      out_X = newlist[-1]['x']
      out_Y = newlist[-1]['y']
    else:    
      # not usable for now but will be implemented in the actual robot deployment.
      temppoint = PointStamped()
      temppoint.header.frame_id = newlist[-1]['frame_id']
      temppoint.header.stamp = rospy.Time(0)
      temppoint.point.z  = 0.0
      temppoint.point.x  = newlist[-1]['x']
      temppoint.point.y  = newlist[-1]['y']
      try:
        tfLisn2 = tf.TransformListener()
      except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
          rospy.sleep(0.1)
          pass
      transformedPoint = tfLisn2.transformPoint(robotFrame + '', temppoint)
      out_X = transformedPoint.point.x
      out_Y = transformedPoint.point.y
  else:
    out_X = float('nan')
    out_Y = float('nan')
  # return the data to the original caller
  return [validity, out_X, out_Y]
#---------------------------------------------------------------------------------------------------------------
def getNeighborMapData(namelist, sharedInformation):
  '''
  this functions aim to generate the latest information for the robot list.
  so far the data structure is defined like this depending on the situation
  '''
  # extract the data based on the namelist
  tempData = []
  for i in range(0, len(sharedInformation)):
    if sharedInformation[i]['robot'] == namelist:
      tempData.append({'timestamp':sharedInformation[i]['timestamp'].to_sec(), 'data':sharedInformation[i]['data']})
  # now perform sorting on the data and extract the latest data
  newlist = sorted(tempData, key=lambda d: d['timestamp']) 
  # after that perform the extraction of the latest info.
  validity = False
  if len(newlist) > 0:
    validity = True
    data     = newlist[0]['data']
  else:
    data    = None
  # return the data to the original caller
  return [validity, data]
#---------------------------------------------------------------------------------------------------------------
def getNeighborMap(namelist, sharedMap):
  '''
  this functions aims to extract the map information from the map given the current data input
  '''
  # extract the data based on the namelist
  tempData = []
  for i in range(0, len(sharedMap)):
    if sharedMap[i]['robot'] == namelist:
      tempData.append({'timestamp':sharedMap[i]['timestamp'].to_sec(), })
  # now perform sorting on the data and extract the latest data
  newlist = sorted(tempData, key=lambda d: d['timestamp']) 
  # after that perform the extraction of the latest 
  return 1
#---------------------------------------------------------------------------------------------------------------
def convertGlobalToLocalFrame(listener, global_frame, robot_frame, trans_point):
  attempt = 0
  while attempt >= 0:
    try:        
      listener.waitForTransform(global_frame, robot_frame, rospy.Time(0), rospy.Duration(10.0))
      point = PoseStamped()
      t = listener.getLatestCommonTime(robot_frame, global_frame)
      point.header.frame_id = global_frame
      point.pose.position.x = trans_point[0]
      point.pose.position.y = trans_point[1]
      point.pose.orientation.w = 1.0
      transformed = listener.transformPose(robot_frame, point)
      return (transformed.pose.position.x, transformed.pose.position.y)
    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
      if attempt > 5:
        attempt = -1
      else:
        attempt = attempt + 1
        pass

#---------------------------------------------------------------------------------------------------------------
def convertLocalToGlobalFrame(listener, robot_frame, global_frame, trans_point):
  attempt = 0
  while attempt >= 0:
    try:        
      listener.waitForTransform(robot_frame, global_frame, rospy.Time(0), rospy.Duration(10.0))
      point = PoseStamped()
      t = listener.getLatestCommonTime(global_frame, robot_frame)
      point.header.frame_id = global_frame
      point.pose.position.x = trans_point[0]
      point.pose.position.y = trans_point[1]
      point.pose.orientation.w = 1.0
      transformed = listener.transformPose(global_frame, point)
      return (transformed.pose.position.x, transformed.pose.position.y)
    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
      if attempt > 5:
        attempt = -1
      else:
        attempt = attempt + 1
        pass

  #---------------------------------------------------------------------------------------------------------------
def convertFrameToFrame(listener, frame1, frame2, trans_point):
  attempt = 0
  while attempt >= 0:
    try:        
      listener.waitForTransform(frame1, frame2, rospy.Time(0), rospy.Duration(10.0))
      point = PoseStamped()
      t = listener.getLatestCommonTime(frame2, frame1)
      point.header.frame_id = frame2
      point.pose.position.x = trans_point[0]
      point.pose.position.y = trans_point[1]
      point.pose.orientation.w = 1.0
      transformed = listener.transformPose(frame2, point)
      return (transformed.pose.position.x, transformed.pose.position.y)
    except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
      if attempt > 5:
        attempt = -1
      else:
        attempt = attempt + 1
        pass


#---------------------------------------------------------------------------------------------------------------
def distributedRP_Metric(inputLoc, robots_position, current_robot_pos, distance_threshold=3.0):
    if len(robots_position) > 1 and calculateLocationDistance(current_robot_pos, inputLoc) <= 6.0:
        # now calculate relative position for each of the robot in the list 
        distanceList = []
        for j in robots_position:
            distanceList.append(calculateLocationDistance(j, inputLoc))
        # now get the largest distance and perform calculation on the data
        maxDistance = max(distanceList)
        if maxDistance > distance_threshold:
            return 1.0
        else:
            temp = maxDistance/distance_threshold
            if temp < 0.01:
                return 0.01
            else:
                return temp
    else:
        return 1.0

#---------------------------------------------------------------------------------------------------------------
def calculateCentroidDistance(frontierPts, robotname, validRobotsList, validRobotsPosition, hysteresis_radius, cutOffDistance):
  # calculate the distance from the centroids
  robot_index   = -1
  distanceList  = []
  nearest       = False
  nearestRobot  = ""
  for i in range(0, len(validRobotsList)):
    if validRobotsList[i] == robotname:
      robot_index = i
      break
  if len(validRobotsList) > 1 and len(validRobotsPosition) > 1:
    if robot_index != -1 and (len(validRobotsPosition) == len(validRobotsList)):
    # make sure it is not longer than the cut off distance then will be considered as valid for others as well
        if calculateLocationDistance(frontierPts,validRobotsPosition[robot_index]) <= cutOffDistance or calculateLocationDistance(frontierPts,validRobotsPosition[robot_index]) >= (hysteresis_radius * 1.0):
          # now start calculating the distance for the points given the robot position and assuming both robot name and the position are the same
            # now start calculating the distance given the robot list and the position
          for j in range(0,len(validRobotsPosition)):
            distanceList.append(calculateLocationDistance(frontierPts,validRobotsPosition[j]))
          # now start extracting the current robot and the position and perform extraction from the robot
          # the whole idea is under voronoi where two points are divided by the partition between the robot and the nearest distance to the centroid are considered.
          index_min = min(range(len(distanceList)), key=distanceList.__getitem__)
          if index_min == robot_index:
            nearest = True
          nearestRobot  = validRobotsList[index_min]
        else:
          nearest = True
          nearestRobot = robotname
    else:
        nearest = True
        nearestRobot = robotname
  else:
      nearest = True
      nearestRobot = robotname
  return nearest, nearestRobot
  
#---------------------------------------------------------------------------------------------------------------
def calculateCentroidDistance2(frontierPts, robotname, validRobotsList, validRobotsPosition, validGoalPosition, cutOffDistance):
  # calculate the distance from the centroids, using the midpoint between each robot and its current goal
  robot_index   = -1
  distanceList  = []
  nearest       = False
  nearestRobot  = ""
  for i in range(0, len(validRobotsList)):
    if validRobotsList[i] == robotname:
      robot_index = i
      break
  if robot_index != -1 and (len(validRobotsPosition) == len(validRobotsList)) and (len(validGoalPosition) == len(validRobotsList)):
  # make sure it is not longer than the cut off distance then will be considered as valid for others as well
    if calculateLocationDistance(frontierPts,validRobotsPosition[robot_index]) < cutOffDistance:
      if len(validRobotsList) > 1 and len(validRobotsPosition) > 1:
        # now start calculating the distance for the points given the robot position and assuming both robot name and the position are the same
          # now start calculating the distance given the robot list and the position
        for j in range(0,len(validRobotsPosition)):
          centroidPos_X = (validRobotsPosition[j][0] + validGoalPosition[j][0]) / 2.0
          centroidPos_Y = (validRobotsPosition[j][1] + validGoalPosition[j][1]) / 2.0
          distanceList.append(calculateLocationDistance(frontierPts,[centroidPos_X, centroidPos_Y]))
        # now start extracting the current robot and the position and perform extraction from the robot
        # the whole idea is under voronoi where two points are divided by the partition between the robot and the nearest distance to the centroid are considered.
        index_min = min(range(len(distanceList)), key=distanceList.__getitem__)
        if index_min == robot_index:
          nearest = True
        nearestRobot  = validRobotsList[index_min]
      else:
        nearest = True
        nearestRobot = robotname
    # if is way above the cut off distance.
    else:
        nearest = True
        nearestRobot = robotname
  else:
      nearest = True
      nearestRobot = robotname
  return nearest, nearestRobot

#---------------------------------------------------------------------------------------------------------------
def calculateNeighborGridMap(inputMap, inputPts, inputRobot, robot_name, globalFrame = '',robot_frame = '',transformPts = False, debug=False):
  validity    = True
  outputCheck = []
  # now checking the neighbor data, save into list and check
  if len(inputMap) > 1:
    for i in range(0, len(inputMap)):
      if not transformPts:
        output_value = gridValueOtherRobotMap(inputMap[i], inputPts)
        outputCheck.append(output_value)
      else:
        if debug == True:
          startTime = time.time()
        # perform transformation of the points if needed
        tf_listener1          = tf.TransformListener()
        tf_listener1.listener.waitForTransform(inputRobot + '/' + robot_fram, robot_name[i] + '/' + robot_frame, rospy.Time(0), rospy.Duration(10.0))
        output_pts1          = convertFrameToFrame(tf_listener1, inputRobot + '/' + robot_frame, robot_name[i] + '/' + robot_frame, inputPts)
        output_value         = gridValueOtherRobotMap(inputMap[i], output_pts1)
        outputCheck.append(output_value)
        if debug == True:
          print("+++ Robot - %s  ---> transform %s from %s" %(inputRobot, inputRobot + '/' + robot_frame, robot_name[i]+ '/' + robot_frame))
          print("+++ Robot %s -- roboot %s   value: %d    input pts: [%.3f, %.3f] transformed pts: [%.3f, %.3f]" %(inputRobot, robot_name[i], output_value, inputPts[0], inputPts[1], output_pts1[0], output_pts1[1]))
          print("time used: %.2f sec" %(time.time()-startTime))
    # if the variable consist of invalid data then return data
    # now checking on the output value for the data
    if len(outputCheck) == len(inputMap):
      # if the same number of the data required 
      for i in range(0, len(outputCheck)):
        if outputCheck[i] > 90:
          validity = False
          break # no need continue if there exist in other robot map
    else:
      print('^^^^^^^^ output doesnt match')

    if validity and debug:
      print('---------------------------------------------------------------------------------------')
      print('input points: [%.4f, %.4f]' %(inputPts[0], inputPts[1]))
      print('input length of data = %d' %(len(inputMap)))
      print('robot name: %s' %(robot_name))
      print('output data: %s' %(outputCheck))
      print('---------------------------------------------------------------------------------------')      

  # return the varaible back to the caller function
  return validity
#---------------------------------------------------------------------------------------------------------------
def gridValueOtherRobotMap(mapData, Xp, distance=2):
    resolution = mapData.info.resolution
    Xstartx = mapData.info.origin.position.x
    Xstarty = mapData.info.origin.position.y

    width = mapData.info.width
    Data  = mapData.data
    # returns grid value at "Xp" location
    # map data:  100 occupied      -1 unknown       0 free
    index = (floor((Xp[1]-Xstarty)/resolution)*width) + \
        (floor((Xp[0]-Xstartx)/resolution))

    outData = squareAreaCheck(Data, index, width, distance)

    if len(outData) > 1:
        if 100 not in outData:
            if max(outData,key=outData.count) == -1 and max(outData) == 0:
                return -1
            elif max(outData,key=outData.count) == -1 and max(outData) == -1:
                return 100
            elif max(outData,key=outData.count) == 0 and max(outData) == 0:
                return 100
            else:
                return -1
        else:
            return 100
    else:
        return 100
        
#--------------------------------------------------------------------------------------------------------------
def calculateNearestRobot(frontierPts, robotname, validRobotsList, validGoalPosition, hysteresis_radius, min_distance, debug=False):
  ''' 
  this function calculate the goal distance between the robot name and the frontier
  this is to make sure the frontier is not broadcast in the near distance of the neighbouring robot 
  '''
  robot_index   = -1
  distanceList  = []
  valid_nearest = True
  nearestRobot  = ""
  for i in range(0, len(validRobotsList)):
    if validRobotsList[i] == robotname:
      robot_index = i
      break
  if robot_index != -1 and (len(validGoalPosition) == len(validRobotsList)):
    robotDistance = calculateLocationDistance(frontierPts, validGoalPosition[robot_index])
    if robotDistance > (hysteresis_radius * 1.0):
      if len(validRobotsList) > 1 and len(validGoalPosition) > 1:
        for j in range(0,len(validGoalPosition)):
          distanceList.append(calculateLocationDistance(frontierPts,validGoalPosition[j]))
        # get nearest index for the minimum distance value
        index_min = min(range(len(distanceList)), key=distanceList.__getitem__)
        # nearest robot must be closer than min_distance and not be the host robot itself
        if distanceList[index_min] <= min_distance and index_min != robot_index:
          valid_nearest = False
          if debug:
            print("Robot %s  - valid nearest - [%f,%f] distance: %f ---> nearest: %s  " %(robotname,\
            frontierPts[0], frontierPts[1], distanceList[index_min], validRobotsList[index_min]))
        nearestRobot  = validRobotsList[index_min]
      else:
        nearestRobot = robotname
    else:
        nearestRobot = robotname
  else:
      nearestRobot = robotname
  return valid_nearest, nearestRobot
#---------------------------------------------------------------------------------------------------------------

#--------------------------------------------------------------------------------------------------------------
def calculateNearestRobotTime(frontierPts, robotname, validRobotsList, validGoalPosition, min_distance, currentTime, frontierTime, debug=False):
  ''' 
  this function calculate the goal distance between the robot name and the frontier
  this is to make sure the frontier is not broadcast in the near distance of the neighbouring robot 
  '''
  robot_index   = -1
  distanceList  = []
  valid_nearest = True
  nearestRobot  = ""
  for i in range(0, len(validRobotsList)):
    if validRobotsList[i] == robotname:
      robot_index = i
      break
  if robot_index != -1 and (len(validGoalPosition) == len(validRobotsList)):
    if len(validRobotsList) > 1 and len(validGoalPosition) > 1:
      for j in range(0,len(validGoalPosition)):
        distanceList.append(calculateLocationDistance(frontierPts,validGoalPosition[j]))
      index_min = min(range(len(distanceList)), key=distanceList.__getitem__)
      dynamic_minDistance = calculateMinDistance(min_distance, frontierTime, currentTime)
      if dynamic_minDistance[1] > 0:
        print(dynamic_minDistance)
        print("robot index: %d   index min: %d     distance : %f" %(robot_index, index_min, distanceList[index_min]))
      if dynamic_minDistance[1] == 0:
        if distanceList[index_min] <= min_distance and index_min != robot_index:
          valid_nearest = False
          if debug:
            print("Robot %s  - valid nearest - [%f,%f] distance: %f ---> nearest: %s  " %(robotname,\
            frontierPts[0], frontierPts[1], distanceList[index_min], validRobotsList[index_min]))
        nearestRobot  = validRobotsList[index_min]
      else:
        nearestRobot = robotname
    else:
      nearestRobot = robotname
  else:
      nearestRobot = robotname
  return valid_nearest, nearestRobot
#---------------------------------------------------------------------------------------------------------------
def calculateCentroidDistanceTime(frontierPts, robotname, validRobotsList,validRobotsPosition, currentTime, frontierTimeList, cutOffDistance):
  # calculate the centroid distance based time designated to the time.
  robot_index   = -1
  distanceList  = []
  nearest       = False
  nearestRobot  = ""
  for i in range(0, len(validRobotsList)):
    if validRobotsList[i] == robotname:
      robot_index = i
      break
  if robot_index != -1 and (len(validRobotsPosition) == len(validRobotsList)):
    # calculate the dynamic cut off distance based on the time for the index time
    dynamic_cutOffDistance = calculateMinDistance(cutOffDistance, frontierTimeList, currentTime)
    # make sure it is not longer than the cut off distance then will be considered as valid for others as well
    if calculateLocationDistance(frontierPts,validRobotsPosition[robot_index]) < dynamic_cutOffDistance[0]:
      if len(validRobotsList) > 1 and len(validRobotsPosition) > 1:
        # now start calculating the distance for the points given the robot position and assuming both robot name and the position are the same
          # now start calculating the distance given the robot list and the position
        for j in range(0,len(validRobotsPosition)):
          distanceList.append(calculateLocationDistance(frontierPts,validRobotsPosition[j]))
        # now start extracting the current robot and the position and perform extraction from the robot
        # the whole idea is under voronoi where two points are divided by the partition between the robot and the nearest distance to the centroid are considered.
        index_min = min(range(len(distanceList)), key=distanceList.__getitem__)
        if index_min == robot_index:
          nearest = True
        nearestRobot  = validRobotsList[index_min]
      else:
        nearest = True
        nearestRobot = robotname
    else:
        nearest = True
        nearestRobot = robotname
  else:
      nearest = True
      nearestRobot = robotname
  return nearest, nearestRobot
#---------------------------------------------------------------------------------------------------------------
def calculateMinDistance(distance, startTime, currentTime, weight = 1.0):
  # shrinks the minimum reject distance in stages as time elapsed since startTime grows past 15s,
  # so stale/soft-filtered frontiers become easier to reclaim the longer they go unclaimed
  output = [0.01, 5]
  if startTime != -1.0:
    time_elapsed = float(currentTime.to_sec() - startTime.to_sec())
    if (weight*time_elapsed) >= 15.0 and (weight*time_elapsed) < 20.0:
      output = [ distance * 3.0 / 4.0, 1]
    elif (weight*time_elapsed) >= 20.0 and (weight*time_elapsed) < 25.0: 
      output = [ distance / 2.0, 2]
    elif (weight*time_elapsed) >= 25.0 and (weight*time_elapsed) < 30.0: 
      output = [ distance / 4.0, 3]
    elif (weight*time_elapsed) >= 30.0:
      print("TIME ----- over 30 sec...")
      output = [ 0.01, 4]
    else:
      output = [distance, 0]
  else:
      output = [distance, 0]
  return output
#---------------------------------------------------------------------------------------------------------------
def calculateValidSoftList(softList, inputCentroid, distanceTolerance = 0.3):
  # checks the centroid isn't a near-duplicate of one already in the soft list
  result = True
  for i in range(0, len(softList)):
    if calculateLocationDistance(softList[i],inputCentroid) < distanceTolerance:
      result = False
      break
  return result

#---------------------------------------------------------------------------------------------------------------
def computeFrontierTierLists(centroids, infoGain, costList, hysteresis_radius):
  # this function aims to compute the list based on the distance of current robot to the goal list
  # the output will be three lists: close-range quarter, mid-range quarter, long-range quarter
  closeRangeQuarterList  = {'infoGain':[], 'costList':[], 'centroids':[]}
  midRangeQuarterList    = {'infoGain':[], 'costList':[], 'centroids':[]}
  longRangeQuarterList   = {'infoGain':[], 'costList':[], 'centroids':[]}
  # now performing the breakpoint depending on the hsyterisis radius
  for i in range(0, len(costList)): # assuming the infoGain and costList are the same length
    if(costList[i] <= hysteresis_radius):
      closeRangeQuarterList['infoGain'].append(infoGain[i])
      closeRangeQuarterList['costList'].append(costList[i])
      closeRangeQuarterList['centroids'].append(centroids[i])
    elif((costList[i] > hysteresis_radius) and (costList[i] <= (hysteresis_radius*2.5))):
      midRangeQuarterList['infoGain'].append(infoGain[i])
      midRangeQuarterList['costList'].append(costList[i])
      midRangeQuarterList['centroids'].append(centroids[i])
    else:
      longRangeQuarterList['infoGain'].append(infoGain[i])
      longRangeQuarterList['costList'].append(costList[i])
      longRangeQuarterList['centroids'].append(centroids[i])
  # now return the list back to the caller function
  return closeRangeQuarterList, midRangeQuarterList, longRangeQuarterList
  
#---------------------------------------------------------------------------------------------------------------
def computeCostDistance(costData, cutOff_distance, factor):
  if costData <= cutOff_distance:
    return costData
  elif costData > cutOff_distance and costData <= (cutOff_distance*1.5):
    return costData * (1.0+(((costData - cutOff_distance)/(cutOff_distance*1.5 - cutOff_distance))*(factor)))
  else:
    return costData * factor 

#---------------------------------------------------------------------------------------------------------------
def insertFrontierToTrajectory(inputTrajectory, inputLocation, minDistance=1.5, minList=5):
  # this functions aims to add the trajecotry to the function given the current trajectory whether it is far enough from the list.
  insertFlag  = False
  if len(inputTrajectory) > minList:
    for i in range(0, len(inputTrajectory)):
      if calculateLocationDistance(inputTrajectory[i], inputLocation) >= minDistance:
        insertFlag = True
        break
  else:
    insertFlag = True
  return insertFlag
#---------------------------------------------------------------------------------------------------------------
def determineRobotMinReject(currentPosition, frontierPts, minRejectDistance, factorRobotSize = 1.0):
  robotDistance = calculateLocationDistance(currentPosition, frontierPts)
  if robotDistance < (factorRobotSize * 10.0):
    return minRejectDistance
  elif robotDistance >= (factorRobotSize * 10.0) and robotDistance < (factorRobotSize * 15.0):
    return minRejectDistance * 1.25
  elif robotDistance >= (factorRobotSize * 15.0) and robotDistance < (factorRobotSize * 20.0):
    return minRejectDistance * 1.50
  elif robotDistance >= (factorRobotSize * 20.0) and robotDistance < (factorRobotSize * 30.0):
    return minRejectDistance * 1.75
  elif robotDistance >= (factorRobotSize * 30.0) and robotDistance < (factorRobotSize * 50.0):
    return minRejectDistance * 2.00
  else:
    return minRejectDistance * 2.50

#---------------------------------------------------------------------------------------------------------------