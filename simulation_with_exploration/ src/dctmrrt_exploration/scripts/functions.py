import rospy
import tf
from numpy import array, number, record
import actionlib
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from actionlib_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry
from nav_msgs.srv import GetPlan
from geometry_msgs.msg import PoseStamped
from numpy import floor
from numpy.linalg import norm
from numpy import inf
import numpy as np
from relative_transform import calculateRobotPoseOrientationWRTFrontier
import operator
# ________________________________________________________________________________

def index_of_point(mapData, Xp):
    resolution = mapData.info.resolution
    Xstartx = mapData.info.origin.position.x
    Xstarty = mapData.info.origin.position.y
    width = mapData.info.width
    index = int((floor((Xp[1]-Xstarty)/resolution) *
                  width)+(floor((Xp[0]-Xstartx)/resolution)))
    return index


def point_of_index(mapData, i):
    y = mapData.info.origin.position.y + (i/mapData.info.width)*mapData.info.resolution
    x = mapData.info.origin.position.x + (float(i-(int(i/mapData.info.width)*(mapData.info.width)))*mapData.info.resolution)
    return array([x, y])
# ________________________________________________________________________________
# information gain: count unknown (-1) cells within radius r of a point, scaled to area
def informationGain(mapData, point, r):
    infoGain = 0.0
    index = index_of_point(mapData, point)
    r_region = int(r/mapData.info.resolution)
    init_index = index-r_region*(mapData.info.width+1)
    for n in range(0, 2*r_region+1):
        start = n*mapData.info.width+init_index
        end = start+2*r_region
        limit = ((start/mapData.info.width)+2)*mapData.info.width
        for i in range(start, end+1):
            if (i >= 0 and i < limit and i < len(mapData.data)):
                if(mapData.data[i] == -1 and norm(array(point)-point_of_index(mapData, i)) <= r):
                    infoGain = infoGain + 1.0
    return infoGain*(mapData.info.resolution**2)
# ________________________________________________________________________________


# subtract overlapping information gain from other centroids within r of the assigned point
def discount(mapData, assigned_pt, centroids, infoGain, r):
    index = index_of_point(mapData, assigned_pt)
    r_region = int(r/mapData.info.resolution)
    init_index = index-r_region*(mapData.info.width+1)
    for n in range(0, 2*r_region+1):
        start = n*mapData.info.width+init_index
        end = start+2*r_region
        limit = ((start/mapData.info.width)+2)*mapData.info.width
        for i in range(start, end+1):
            if (i >= 0 and i < limit and i < len(mapData.data)):
                for j in range(0, len(centroids)):
                    current_pt = centroids[j]
                    if(mapData.data[i] == -1 and norm(point_of_index(mapData, i)-current_pt) <= r and norm(point_of_index(mapData, i)-assigned_pt) <= r):
                        infoGain[j] = infoGain[j] - 1.0
    return infoGain


def discount2(mapData, assigned_pt, centroids, infoGain, r):
    for j in range(0, len(infoGain)):
        temp_infoGain = 0.0
        index = index_of_point(mapData, centroids[j])
        r_region = int(r/mapData.info.resolution)
        init_index = index-r_region*(mapData.info.width+1)
        for n in range(0, 2*r_region+1):
            start = n*mapData.info.width+init_index
            end = start+2*r_region
            limit = ((start/mapData.info.width)+2)*mapData.info.width
            for i in range(start, end+1):
                if (i >= 0 and i < limit and i < len(mapData.data)):
                    if(mapData.data[i] == -1 and norm(array(centroids[j]) - point_of_index(mapData, i)) <= r and norm(point_of_index(mapData, i)-assigned_pt) <= r):
                        temp_infoGain += 0.9
        infoGain[j] -= (temp_infoGain*(mapData.info.resolution**2))
    return infoGain
# ________________________________________________________________________________
# scores a candidate location by how far it is from the nearest other robot (1.0 = clear of all robots)
def relativePositionMetric(inputLoc, robotIndex, robots_position, distance_threshold=3.0):
    if len(robots_position) > 1:
        inputList = []
        for i in range(0, len(robots_position)):
            if i != robotIndex:
                inputList.append(robots_position[i])
        distanceList = []
        for j in inputList:
            distanceList.append(calculateLocationDistance(j, inputLoc))
        minDistance = min(distanceList)
        if minDistance > distance_threshold:
            return 1.0
        else:
            temp = minDistance/distance_threshold
            if temp < 0.1:
                return 0.1
            else:
                return temp
    else:
        return 1.0

# ________________________________________________________________________________
def getMaxRevenueForRobot(revenue_record, id_record, robotID):
    extracted_index   = []
    extracted_revenue = []
    # assumes revenue_record and id_record have the same length
    for i in range(0, len(id_record)):
        if id_record[i] == robotID:
            extracted_index.append(i)
            extracted_revenue.append(revenue_record[i])
    if len(extracted_revenue) > 0:
        max_idx = extracted_revenue.index(max(extracted_revenue))
        return extracted_index[max_idx]
    else:
        return -1 # denote skip
# ________________________________________________________________________________
def calculateLocationDistance(input_loc, dest_loc):
    return(np.sqrt(np.power(input_loc[0]-dest_loc[0],2) + np.power(input_loc[1]-dest_loc[1],2)))

# ________________________________________________________________________________
def calcDynamicTimeThreshold(curr_pos, goal_pos, time_per_meter):
    # scales the allowed mission time with travel distance, capped beyond 10m
    dist1 = np.sqrt(np.power(curr_pos[0]-goal_pos[0],2) + np.power(curr_pos[1]-goal_pos[1],2))
    if dist1 < 1.0:
        return time_per_meter
    elif dist1 >= 1.0 and dist1 <= 10.0:
        return int(time_per_meter * np.abs(dist1))
    else:
        return int(time_per_meter * 11.0)
    

# ________________________________________________________________________________
def pathCost(path):
    if (len(path) > 0):
        i = len(path)/2
        p1 = array([path[i-1].pose.position.x, path[i-1].pose.position.y])
        p2 = array([path[i].pose.position.x, path[i].pose.position.y])
        return norm(p1-p2)*(len(path)-1)
    else:
        return inf
# ________________________________________________________________________________


def unvalid(mapData, pt):
    index = index_of_point(mapData, pt)
    r_region = 5
    init_index = index-r_region*(mapData.info.width+1)
    for n in range(0, 2*r_region+1):
        start = n*mapData.info.width+init_index
        end = start+2*r_region
        limit = ((start/mapData.info.width)+2)*mapData.info.width
        for i in range(start, end+1):
            if (i >= 0 and i < limit and i < len(mapData.data)):
                if(mapData.data[i] == 1):
                    return True
    return False
# ________________________________________________________________________________
def Nearest(V, x):
    n = inf
    i = 0
    for i in range(0, V.shape[0]):
        n1 = norm(V[i, :]-x)
        if (n1 < n):
            n = n1
            result = i
    return result

# ________________________________________________________________________________
def Nearest2(V, x):
    n = inf
    result = 0
    for i in range(0, len(V)):
        n1 = norm(V[i]-x)

        if (n1 < n):
            n = n1
    return i
# ________________________________________________________________________________
def gridValueMergedMap(mapData, Xp, distance=4):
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
            elif max(outData,key=outData.count) == -1 and max(outData) == -1 and 0 not in outData:
                return 100
            elif max(outData,key=outData.count) == -1 and max(outData) == -1 and 0 in outData:
                return -1
            elif max(outData,key=outData.count) == 0 and -1 in outData:
                return -1
            else:
                return -1
        else:
            return 100
    else:
        return 100
# ________________________________________________________________________________
def radiusAreaCheck(mapData, point, thresholdData, distance=1.0):
    outputList = []
    outputData = -1  
    index = index_of_point(mapData, point)
    r_region = int(distance/mapData.info.resolution)
    init_index = index-r_region*(mapData.info.width+1)
    for n in range(0, 2*r_region+1):
        outputList1 = []
        start = n*mapData.info.width+init_index
        end = start+2*r_region
        limit = ((start/mapData.info.width)+2)*mapData.info.width
        for i in range(start, end+1):
            if (i >= 0 and i < limit and i < len(mapData.data)):
                if(mapData.data[i] > thresholdData and norm(array(point)-point_of_index(mapData, i)) <= distance):
                    outputData = 100
                    break
                else:
                    outputList1.append(mapData.data[i])
        if outputData > thresholdData:
            break
        else:
            if len(outputList1) > 0:
                outputList.append(max(outputList1))
            else:
                outputList.append(-1)

    # now do the final checking of the map
    if outputData > thresholdData:
        return outputData
    else:
        return max(outputList)
# ________________________________________________________________________________
def squareAreaCheck(data, index, width, distance=2):
    # now using the data to perform a square area check on the data for removing the invalid point
    dataOutList = []
    for j in range(-1*distance, distance+1):
        for i in range(int(index)+((width*j)-distance), int(index)+((width*j)+distance)):
            if i < len(data):
                dataOutList.append(data[int(i)])
    return dataOutList

# ________________________________________________________________________________
def squareAreaCheckMax(data, index, width, threshold, distance=2):
    # now using the data to perform a square area check on the data for removing the invalid point
    dataOutList = 0.0
    for j in range(-1*distance, distance+1):
        for i in range(int(index)+((width*j)-distance), int(index)+((width*j)+distance)):
            if i < len(data):
                if dataOutList > threshold:
                    dataOutList = threshold + 1
                    break
                elif data[int(i)] > dataOutList:
                    dataOutList = data[int(i)]
    return dataOutList
# ________________________________________________________________________________
def gridValue(mapData, Xp):
    resolution = mapData.info.resolution
    Xstartx = mapData.info.origin.position.x
    Xstarty = mapData.info.origin.position.y

    width = mapData.info.width
    Data = mapData.data
    # returns grid value at "Xp" location
    # map data:  100 occupied      -1 unknown       0 free
    index = (floor((Xp[1]-Xstarty)/resolution)*width) + \
        (floor((Xp[0]-Xstartx)/resolution))

    outData = squareAreaCheck(Data, index, width, distance=3)
    if len(outData) > 1:
        return max(outData)
    else:
        return 100
# ________________________________________________________________________________
def gridValueMax(mapData, Xp, thresholdValue=50):
    resolution = mapData.info.resolution
    Xstartx = mapData.info.origin.position.x
    Xstarty = mapData.info.origin.position.y

    width = mapData.info.width
    Data = mapData.data
    # returns grid value at "Xp" location
    # map data:  100 occupied      -1 unknown       0 free
    index = (floor((Xp[1]-Xstarty)/resolution)*width) + \
        (floor((Xp[0]-Xstartx)/resolution))

    outData = squareAreaCheckMax(Data, index, width, thresholdValue, distance=3)

    return outData
# ________________________________________________________________________________
def getHigestIndex(revenueList,  attempt):
    # get the maximum index number 
    if len(revenueList) > 1:
        tempList = sorted(revenueList, reverse=True)
        maxValue = tempList[attempt]
        index = revenueList.index(maxValue)
        return index
    elif len(revenueList) == 1:
        return 0
    elif len(revenueList) == 0:
        return -1
# ________________________________________________________________________________
def getHigestIndexDistance(revenueList, attempt, robotPos, frontierDist, maxDistance, incrementalValue):
    # get the maximum index number, bucketing frontiers into distance bands first
    if len(revenueList) > 1 and attempt < len(revenueList):
        distanceList = []
        for qqx in range(0, len(frontierDist)):
            distanceList.append(calculateLocationDistance(frontierDist[qqx], robotPos))
        reorderedList = []
        startValue = 0.0
        while(startValue <= maxDistance) or len(reorderedList) == len(revenueList):
            tempList = []
            for ijy in range(0, len(distanceList)):
                if distanceList[ijy] >= startValue and distanceList[ijy] < (startValue + incrementalValue):
                    tempList.append(revenueList[ijy])
            # now start evaluating revenueList
            if len(tempList) > 1:
                reorderedList.append(sorted(tempList, reverse=True))
            elif len(tempList) == 1:
                reorderedList.append(tempList[0])
            # update the start value
            startValue += incrementalValue
        if len(reorderedList) == len(revenueList):
        # now start evaluating number
            maxValue = reorderedList[attempt]
            index = revenueList.index(maxValue)
        else:
            tempList = sorted(revenueList, reverse=True)
            maxValue = tempList[attempt]
            index = revenueList.index(maxValue)
            print(" @@@@@@ length does not match  %d to %d"  %(len(reorderedList), len(revenueList)))
        return index
    elif len(revenueList) == 1:
        return 0
    elif len(revenueList) == 0:
        return -1
    else:
        return 0

# ________________________________________________________________________________
def obtainSortedRevenueList(revenueList, frontierList, robotPose, robotYaw, angleThreshold=1.9):
    revenue_list_0   = []
    revenue_list_1   = []
    revenue_list_2   = []
    revenue_list_3   = []
    revenue_list_4   = []
    revenue_list_5   = []
    # now define the robot pose
    RobotConvertedStampedPose = PoseStamped()
    RobotConvertedStampedPose.pose.position.x    = robotPose[0] 
    RobotConvertedStampedPose.pose.position.y    = robotPose[1]
    RobotConvertedStampedPose.pose.orientation.z = robotYaw[2]
    RobotConvertedStampedPose.pose.orientation.w = robotYaw[3]
    # Now start splitting the revenue based on revenue and distance
    for ijjj in range(0, len(revenueList)):
        distance   = (calculateLocationDistance(frontierList[ijjj], robotPose))
        angleDelta = calculateRobotPoseOrientationWRTFrontier(RobotConvertedStampedPose, frontierList[ijjj])
        if distance >= 0.0 and distance < 3.0:
            if angleDelta > angleThreshold:
                revenue_list_0.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
            else:
                revenue_list_1.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
        elif distance >= 3.0 and distance < 7.0:
            if angleDelta > angleThreshold:
                revenue_list_1.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
            else:
                revenue_list_2.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
        elif distance >= 7.0 and distance < 13.0:
            if angleDelta > angleThreshold:
                revenue_list_2.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
            else:
                revenue_list_3.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
        elif distance >= 13.0 and distance < 18.0:
            if angleDelta > angleThreshold:
                revenue_list_3.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
            else:
                revenue_list_4.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
        elif distance >= 18.0 and distance < 28.0:
            if angleDelta > angleThreshold:
                revenue_list_4.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
            else:
                revenue_list_5.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
        elif distance >= 28.0:
            revenue_list_5.append({"revenue": revenueList[ijjj], "frontier": frontierList[ijjj], "distance":distance, "angleDelta": angleDelta})
    # now perform sorting if have
    if len(revenue_list_0) > 1:
        revenue_list_0.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    if len(revenue_list_1) > 1:
        revenue_list_1.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    if len(revenue_list_2) > 1:
        revenue_list_2.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    if len(revenue_list_3) > 1:
        revenue_list_3.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    if len(revenue_list_4) > 1:
        revenue_list_4.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    if len(revenue_list_5) > 1:
        revenue_list_5.sort(key=lambda tempList: (tempList["angleDelta"], tempList["revenue"]), reverse=True)
    # combine the distance-banded, angle-prioritized lists back into one ranking
    outputList = []
    outputList.extend(revenue_list_0)
    outputList.extend(revenue_list_1)
    outputList.extend(revenue_list_2)
    outputList.extend(revenue_list_3)
    outputList.extend(revenue_list_4)
    outputList.extend(revenue_list_5)
    # do a sanity check whether the list is the same as input of the system
    if len(outputList) != len(revenueList):
        print("$$$$ THE REVENUE LIST AND OUTPUT IS NOT THE SAME!!! %d AND %d" %(len(outputList), len(revenueList)))
    # now return the data back to the output list
    return outputList
            

# ________________________________________________________________________________

def informationGainDistributedFunction(mapData, point, r, trajectoryData, trajectoryLength=2.0):
    infoGainOutput   = 0.0
    withinTrajectory = False
    # skip info-gain scoring if the point lies on a robot's recent trajectory (already explored)
    for qqi in range(0, len(trajectoryData)):
        if calculateLocationDistance(point, trajectoryData[qqi]['point']) <= trajectoryLength:
            withinTrajectory = True
            break

    if not withinTrajectory:
        infoGain = 0.0
        index = index_of_point(mapData, point)
        r_region = int(r/mapData.info.resolution)
        init_index = index-r_region*(mapData.info.width+1)
        for n in range(0, 2*r_region+1):
            start = n*mapData.info.width+init_index
            end = start+2*r_region
            limit = ((start/mapData.info.width)+2)*mapData.info.width
            for i in range(start, end+1):
                if (i >= 0 and i < limit and i < len(mapData.data)):
                    if(mapData.data[i] == -1 and norm(array(point)-point_of_index(mapData, i)) <= r):
                        infoGain = infoGain + 1.0
        infoGainOutput = infoGain*(mapData.info.resolution**2)
    else:
        infoGainOutput = 0.0
    return infoGainOutput, withinTrajectory
# ________________________________________________________________________________
def checkWithinTrajectory(point, trajectoryData, trajectoryLength=2.0):
    withinTrajectory = False
    index            = -1
    distance         = 0.0
    for qqi in range(0, len(trajectoryData)):
        distance = calculateLocationDistance(point, trajectoryData[qqi]['point'])
        if  distance <= trajectoryLength:
            withinTrajectory = True
            index            = qqi
            break
    return withinTrajectory, index, distance
# ________________________________________________________________________________
def checkOwnTrajectory(inputTrajectory, frontierPts, currentPos, laserScanDistance=5.5):
    # lower value   = closer to the trajectory
    # higher value  = further away from the trajectory
    outputData = 1.0
    # now working on the trajectory to see the distance of pointer is within the trajecory of the robotr?
    distance = calculateLocationDistance(frontierPts, currentPos)
    if distance > laserScanDistance:
        dist_List = []
        for q in range(0, len(inputTrajectory)):
            dist_List.append(calculateLocationDistance(frontierPts, inputTrajectory[q]['point']))
        if len(dist_List) > 1:
            min_Dist = min(dist_List)
            outputData = 1.0/(2.0**(0.5*(laserScanDistance - min(laserScanDistance, min_Dist))))
        else:
            outputData = 1.0/(2.0**(0.5*(laserScanDistance - min(laserScanDistance, distance))))
    return outputData

# ________________________________________________________________________________
def filterCentroidDistance(rawCentroids, robot_pos, distanceThreshold=5.0):
    outputArray = []
    for ji1 in range(0, len(rawCentroids)):
        if calculateLocationDistance(rawCentroids[ji1], robot_pos['position']) > distanceThreshold:
            outputArray.append(rawCentroids[ji1].copy())
    return outputArray

# ________________________________________________________________________________
def combinedInfoCheckCostMap(occupancyMap, costMap, point, costmapThres, radius):
    outputList = []
    outputData = -1 
    infoGain = 0.0
    index = index_of_point(occupancyMap, point)
    r_region = int(radius/occupancyMap.info.resolution)
    init_index = index-r_region*(occupancyMap.info.width+1)
    for n in range(0, 2*r_region+1):
        outputList1 = []
        start = n*occupancyMap.info.width+init_index
        end = start+2*r_region
        limit = ((start/occupancyMap.info.width)+2)*occupancyMap.info.width
        for i in range(start, end+1):
            if (i >= 0 and i < limit and i < len(occupancyMap.data)):
                if(occupancyMap.data[i] == -1 and norm(array(point)-point_of_index(occupancyMap, i)) <= radius):
                    infoGain = infoGain + 1.0
                if(costMap.data[i] >= costmapThres and norm(array(point)-point_of_index(occupancyMap, i)) <= radius):
                    outputData = costmapThres + 1
                    break
                else:
                    outputList1.append(costMap.data[i])
        if outputData > costmapThres:
            infoGain = 0.0
            break
        else:
            if len(outputList1) > 0:
                outputList.append(max(outputList1))    
            else:
                outputList.append(0)
    # return two information for the map given the current files.
    if outputData < costmapThres:
        return infoGain*(occupancyMap.info.resolution**2), max(outputList)
    else:
        return 0.0, outputList

# ________________________________________________________________________________