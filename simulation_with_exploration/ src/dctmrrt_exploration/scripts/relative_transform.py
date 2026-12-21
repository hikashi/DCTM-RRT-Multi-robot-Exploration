#!/usr/bin/env python3
'''
This library aims to provide the relative transform for the robot to calculate the frontiers and robot position.
This served as a mini TF tree to maintain base information needed for the robot to transform.
'''
import rospy
import tf
import math
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from tf.transformations import euler_from_quaternion, quaternion_from_euler, \
                               quaternion_matrix, quaternion_from_matrix
from std_msgs.msg import Header
import numpy as np

# --------------------------------------------------------------------------
# robot1_initial_pose / robot2_initial_pose: initial global position of robot1 / robot2
# local_robot1_initial_pose / local_robot2_initial_pose: local position of robot1 / robot2 at initialization
# local_robot1_current_pose / local_robot2_current_pose: local position of robot1 / robot2 at current time
# returns: relative pose of robot2 with respect to robot1

def PoseStamped_2_mat(p):
  q       = p.pose.orientation
  pos     = p.pose.position
  T       = quaternion_matrix([q.x, q.y, q.z, q.w])
  T[:3,3] = np.array([pos.x, pos.y, pos.z])
  return T

def createPointZ(p):
  q       = p.pose.orientation
  pos     = p.pose.position
  T       = quaternion_matrix([q.x, q.y, q.z, q.w])
  T[:3,3] = np.array([pos.x, pos.y, pos.z + 1.0])
  return T

def euler_from_quaternion(p):
  q       = p.pose.orientation
  t0 = +2.0 * (q.w * q.x + q.y * q.z)
  t1 = +1.0 - 2.0 * (q.x * q.x + q.y * q.y)
  roll_x = math.atan2(t0, t1)

  t2 = +2.0 * (q.w * q.y - q.z * q.x)
  t2 = +1.0 if t2 > +1.0 else t2
  t2 = -1.0 if t2 < -1.0 else t2
  pitch_y = math.asin(t2)

  t3 = +2.0 * (q.w * q.z + q.x * q.y)
  t4 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
  yaw_z = math.atan2(t3, t4)

  return roll_x, pitch_y, yaw_z # in radians

def calculateYawFromQuarternion(p):
  q       = p.pose.orientation
  t3 = +2.0 * (q.w * q.z + q.x * q.y)
  t4 = +1.0 - 2.0 * (q.y * q.y + q.z * q.z)
  yaw_z = math.atan2(t3, t4)

  return yaw_z # in radians

def Mat_2_posestamped(m,frame_id_in="test"):
  q = quaternion_from_matrix(m)
  p = PoseStamped(header = Header(frame_id=frame_id_in), #robot.get_planning_frame()
                  pose=Pose(position=Point(*m[:3,3]), 
                  orientation=Quaternion(*q)))
  return p

def Mat_2_position_orientation(m):
  q = quaternion_from_matrix(m)
  return m[:3,3], q

def T_inv(T_in):
  # inverse of a homogeneous transform: transpose the rotation block, re-derive translation from it
  R_in = T_in[:3,:3]
  t_in = T_in[:3,[-1]]
  R_out = R_in.T
  t_out = -np.matmul(R_out,t_in)
  return np.vstack((np.hstack((R_out,t_out)),np.array([0, 0, 0, 1])))

# ----------------------------------------------------------------------------------------------
def calculateRelatedPose(robot1_initial_pose, robot2_initial_pose,
local_robot1_initial_pose, local_robot2_initial_pose,
local_robot1_current_pose, local_robot2_current_pose):
  robot1_initial_tf_pose        = PoseStamped_2_mat(robot1_initial_pose)
  robot2_initial_tf_pose        = PoseStamped_2_mat(robot2_initial_pose)
  local_robot1_initial_tf_pose  = PoseStamped_2_mat(local_robot1_initial_pose)
  local_robot2_initial_tf_pose  = PoseStamped_2_mat(local_robot2_initial_pose)
  local_robot1_current_tf_pose  = PoseStamped_2_mat(local_robot1_current_pose)
  local_robot2_current_tf_pose  = PoseStamped_2_mat(local_robot2_current_pose)

  inv_local_robot1_initial_tf_pose = T_inv(local_robot1_initial_tf_pose)
  inv_local_robot2_initial_tf_pose = T_inv(local_robot2_initial_tf_pose)


  global_robot1_pose_tf = np.matmul(robot1_initial_tf_pose, (np.matmul(inv_local_robot1_initial_tf_pose, local_robot1_current_tf_pose)))
  global_robot2_pose_tf = np.matmul(robot2_initial_tf_pose, (np.matmul(inv_local_robot2_initial_tf_pose, local_robot2_current_tf_pose))) 

  robot2_wrt_robot1_pose_tf = np.matmul(T_inv(global_robot1_pose_tf),global_robot2_pose_tf)

  robot2_wrt_robot1_pose = Mat_2_posestamped(robot2_wrt_robot1_pose_tf, frame_id_in="test")
  return robot2_wrt_robot1_pose

# ----------------------------------------------------------------------------------------------
def calculateRelatedPosition(robot1_initial_pose, robot2_initial_pose,
local_robot1_initial_pose, local_robot2_initial_pose,
local_robot1_current_pose, local_robot2_current_pose):
  robot1_initial_tf_pose        = PoseStamped_2_mat(robot1_initial_pose)
  robot2_initial_tf_pose        = PoseStamped_2_mat(robot2_initial_pose)
  local_robot1_initial_tf_pose  = PoseStamped_2_mat(local_robot1_initial_pose)
  local_robot2_initial_tf_pose  = PoseStamped_2_mat(local_robot2_initial_pose)
  local_robot1_current_tf_pose  = PoseStamped_2_mat(local_robot1_current_pose)
  local_robot2_current_tf_pose  = PoseStamped_2_mat(local_robot2_current_pose)

  global_robot1_pose_tf = np.matmul(robot1_initial_tf_pose, np.matmul(T_inv(local_robot1_initial_tf_pose), local_robot1_current_tf_pose)) 
  global_robot2_pose_tf = np.matmul(robot2_initial_tf_pose, np.matmul(T_inv(local_robot2_initial_tf_pose), local_robot2_current_tf_pose)) 

  robot2_wrt_robot1_pose_tf = np.matmul(T_inv(global_robot1_pose_tf),global_robot2_pose_tf)

  robot2_wrt_robot1_position, robot2_wrt_robot1_orientation = Mat_2_position_orientation(robot2_wrt_robot1_pose_tf)
  return robot2_wrt_robot1_position, robot2_wrt_robot1_orientation # return only x y z of the location

# ----------------------------------------------------------------------------------------------
def calculateRelatedPoseLocal(robot1_initial_pose, robot2_initial_pose, local_robot1_initial_pose, local_robot2_initial_pose, local_robot2_current_pose):
  robot1_initial_tf_pose        = PoseStamped_2_mat(robot1_initial_pose)
  robot2_initial_tf_pose        = PoseStamped_2_mat(robot2_initial_pose)
  local_robot1_initial_tf_pose  = PoseStamped_2_mat(local_robot1_initial_pose)
  local_robot2_initial_tf_pose  = PoseStamped_2_mat(local_robot2_initial_pose)
  local_robot2_current_tf_pose  = PoseStamped_2_mat(local_robot2_current_pose)

  relative_initial_robot12   = np.matmul(T_inv(robot1_initial_tf_pose), robot2_initial_tf_pose)
  relative_pose_robot2_local = np.matmul(T_inv(local_robot2_initial_tf_pose), local_robot2_current_tf_pose)

  robot2_wrt_robot1_frame_tf = np.matmul(np.matmul(relative_initial_robot12, relative_pose_robot2_local),local_robot1_initial_tf_pose)

  robot2_wrt_robot1_pose = Mat_2_posestamped(robot2_wrt_robot1_frame_tf, frame_id_in="test")

  return robot2_wrt_robot1_pose

# ----------------------------------------------------------------------------------------------
# calculate robot1's pose using only robot2's local current pose (no robot1 current pose available)
def calculateRelatedPositionLocal(robot1_initial_pose, robot2_initial_pose, local_robot1_initial_pose, local_robot2_initial_pose, local_robot2_current_pose):
  robot1_initial_tf_pose        = PoseStamped_2_mat(robot1_initial_pose)
  robot2_initial_tf_pose        = PoseStamped_2_mat(robot2_initial_pose)
  local_robot1_initial_tf_pose  = PoseStamped_2_mat(local_robot1_initial_pose)
  local_robot2_initial_tf_pose  = PoseStamped_2_mat(local_robot2_initial_pose)
  local_robot2_current_tf_pose  = PoseStamped_2_mat(local_robot2_current_pose)

  relative_initial_robot12   = np.matmul(T_inv(robot1_initial_tf_pose), robot2_initial_tf_pose)
  relative_pose_robot2_local = np.matmul(T_inv(local_robot2_initial_tf_pose), local_robot2_current_tf_pose)

  robot2_wrt_robot1_frame_tf = np.matmul(np.matmul(relative_initial_robot12, relative_pose_robot2_local),local_robot1_initial_tf_pose)

  robot2_wrt_robot1_position, robot2_wrt_robot1_orientation = Mat_2_position_orientation(robot2_wrt_robot1_frame_tf)

  return robot2_wrt_robot1_position, robot2_wrt_robot1_orientation # return only x y z of the location

# ----------------------------------------------------------------------------------------------
def getTransformedDetectedPoint(rosData, predefinedRobotList1,predefinedRobotList2, initialRobotPose, initialLocalRobotPose, local_robot_name):
  if local_robot_name in rosData.header.frame_id:
    # if the robot name is matching local robot name
    X = rosData.point.x
    Y = rosData.point.y
    Z = rosData.point.z
    ownself = True
  else:
    # perform translation
    # get robot name and index
    index1       = -1
    local_index1 = -1
    index2       = -1
    local_index2 = -1
    for i in range(0, len(predefinedRobotList1)):
      if predefinedRobotList1[i] in rosData.header.frame_id:
        index1 = i
        break
    for i in range(0, len(predefinedRobotList1)):
      if predefinedRobotList1[i] == local_robot_name:
        local_index1 = i
        break
    for i in range(0, len(predefinedRobotList2)):
      if predefinedRobotList1[i] in rosData.header.frame_id:
        index2 = i
        break
    for i in range(0, len(predefinedRobotList2)):
      if predefinedRobotList1[i] == local_robot_name:
        local_index2 = i
        break
    if index1 == -1 or local_index1 == -1 or index2 == -1 or local_index2 == -1:
      X = float('nan')
      Y = float('nan')
      Z = float('nan')
      ownself = False
    else:
      robot1_initial_pose       = PoseStamped()
      robot2_initial_pose       = PoseStamped()
      local_robot1_initial_pose = PoseStamped() 
      local_robot2_initial_pose = PoseStamped() 
      local_robot2_current_pose = PoseStamped() 
      robot1_initial_pose.pose.orientation.w         = 0.0
      robot2_initial_pose.pose.orientation.w         = 0.0
      local_robot1_initial_pose.pose.orientation.w   = 0.0
      local_robot2_initial_pose.pose.orientation.w   = 0.0
      local_robot2_current_pose.pose.orientation.w   = 0.0
      robot1_initial_pose.pose.position.x = initialRobotPose[local_index1][0]
      robot1_initial_pose.pose.position.y = initialRobotPose[local_index1][1]
      robot2_initial_pose.pose.position.x = initialRobotPose[index1][0]
      robot2_initial_pose.pose.position.y = initialRobotPose[index1][1]
      local_robot1_initial_pose.pose.position.x = initialLocalRobotPose[local_index2][0]
      local_robot1_initial_pose.pose.position.y = initialLocalRobotPose[local_index2][1]
      local_robot2_initial_pose.pose.position.x = initialLocalRobotPose[index2][0]
      local_robot2_initial_pose.pose.position.y = initialLocalRobotPose[index2][1]
      local_robot2_current_pose.pose.position.x = rosData.point.x
      local_robot2_current_pose.pose.position.y = rosData.point.y
      local_robot2_current_pose.pose.position.z = rosData.point.z
      # perform transformation
      position, _ = calculateRelatedPositionLocal(robot1_initial_pose, robot2_initial_pose, local_robot1_initial_pose, local_robot2_initial_pose, local_robot2_current_pose)
      X = position[0]
      Y = position[1]
      Z = position[2]
      ownself = False
  # return the X, Y, Z using the predefined value from the system.
  # also return the statement whether the data is the robot ownself or not
  return X, Y, Z, ownself
  # ----------------------------------------------------------------------------------------------
def getTransformedInvalidPoint(rosPoint, robotID, predefinedRobotList1, predefinedRobotList2, initialRobotPose, initialLocalRobotPose, local_robot_name):
  if local_robot_name in robotID:
    # if the robot name is matching local robot name
    X = rosPoint.x
    Y = rosPoint.y
    Z = rosPoint.z
    ownself = True
  else:
    # perform translation
    # get robot name and index
    index1       = -1
    local_index1 = -1
    index2       = -1
    local_index2 = -1
    for i in range(0, len(predefinedRobotList1)):
      if predefinedRobotList1[i] in robotID:
        index1 = i
        break
    for i in range(0, len(predefinedRobotList1)):
      if predefinedRobotList1[i] == local_robot_name:
        local_index1 = i
        break
    for i in range(0, len(predefinedRobotList2)):
      if predefinedRobotList2[i] in robotID:
        index2 = i
        break
    for i in range(0, len(predefinedRobotList2)):
      if predefinedRobotList2[i] == local_robot_name:
        local_index2 = i
        break
    if index1 == -1 or local_index1 == -1 or index2 == -1 or local_index2 == -1:
      X = float('nan')
      Y = float('nan')
      Z = float('nan')
      ownself = False
      print('Robot: %s cannot find any transform for the robot: %s' %(local_robot_name, robotID))
    else:
      robot1_initial_pose       = PoseStamped()
      robot2_initial_pose       = PoseStamped()
      local_robot1_initial_pose = PoseStamped() 
      local_robot2_initial_pose = PoseStamped() 
      local_robot2_current_pose = PoseStamped() 
      robot1_initial_pose.pose.orientation.w         = 0.0
      robot2_initial_pose.pose.orientation.w         = 0.0
      local_robot1_initial_pose.pose.orientation.w   = 0.0
      local_robot2_initial_pose.pose.orientation.w   = 0.0
      local_robot2_current_pose.pose.orientation.w   = 0.0
      robot1_initial_pose.pose.position.x = initialRobotPose[local_index1][0]
      robot1_initial_pose.pose.position.y = initialRobotPose[local_index1][1]
      robot2_initial_pose.pose.position.x = initialRobotPose[index1][0]
      robot2_initial_pose.pose.position.y = initialRobotPose[index1][1]
      local_robot1_initial_pose.pose.position.x = initialLocalRobotPose[local_index2][0]
      local_robot1_initial_pose.pose.position.y = initialLocalRobotPose[local_index2][1]
      local_robot2_initial_pose.pose.position.x = initialLocalRobotPose[index2][0]
      local_robot2_initial_pose.pose.position.y = initialLocalRobotPose[index2][1]
      local_robot2_current_pose.pose.position.x = rosPoint.x
      local_robot2_current_pose.pose.position.y = rosPoint.y
      local_robot2_current_pose.pose.position.z = rosPoint.z
      # perform transformation
      position, orientation = calculateRelatedPositionLocal(robot1_initial_pose, robot2_initial_pose, local_robot1_initial_pose, local_robot2_initial_pose, local_robot2_current_pose)
      X = position[0]
      Y = position[1]
      Z = position[2]
      ownself = False
  return X, Y, Z, ownself
  # ----------------------------------------------------------------------------------------------
# angle between the robot's current heading and the direction to a frontier point (0 = facing it directly)
def calculateRobotPoseOrientationWRTFrontier(robotPose, frontierPts):
  currAng = calculateYawFromQuarternion(robotPose)
  current_direction = np.array([math.cos(currAng), math.sin(currAng)])
  current_direction = current_direction / np.linalg.norm(current_direction)   # normalize the vector of the robot
  target_direction = np.array([robotPose.pose.position.x-frontierPts[0], robotPose.pose.position.y-frontierPts[1]])
  target_direction = target_direction / np.linalg.norm(target_direction)      # normalize the vector of target direction
  # determine the current heading and frontier position
  delta_theta = math.atan2(np.linalg.norm(np.cross(target_direction, current_direction)), np.dot(target_direction,current_direction))
  return delta_theta

# ----------------------------------------------------------------------------------------------
# ad-hoc manual test of the transform/angle math above using hardcoded sample poses
def node():
  rospy.init_node('relative-transform-position', anonymous=False)

  robot1_initial_pose       = PoseStamped()
  robot2_initial_pose       = PoseStamped()
  local_robot1_initial_pose = PoseStamped()
  local_robot2_initial_pose = PoseStamped()
  local_robot1_current_pose = PoseStamped()
  local_robot2_current_pose = PoseStamped()

# =========================================================
# calculate robot 2 position in robot 1 coordinate system
  local_robot2_current_pose.pose.position.x  = 2.0
  local_robot2_current_pose.pose.position.y  = 2.0

  local_robot1_initial_pose.pose.position.x  = 0.0
  local_robot1_initial_pose.pose.position.y  = 0.0

  local_robot2_initial_pose.pose.position.x  = 0.0
  local_robot2_initial_pose.pose.position.y  = 0.0

  robot2_initial_pose.pose.position.x = 4.0
  robot2_initial_pose.pose.position.y = 0.0

  robot1_initial_pose.pose.position.x = 0.0
  robot1_initial_pose.pose.position.y = 0.0
# =========================================================
  robot1CurrentPoseRelative = calculateRelatedPositionLocal(robot1_initial_pose, robot2_initial_pose, local_robot1_initial_pose, local_robot2_initial_pose, local_robot2_current_pose)
  print(robot1CurrentPoseRelative)

# =========================================================
# calculate angle related stuffs
  local_robot1_current_pose.pose.position.x     = 2.19012855148
  local_robot1_current_pose.pose.position.y     = 2.63731278161

  local_robot1_current_pose.pose.orientation.z  = -0.850815697349
  local_robot1_current_pose.pose.orientation.w  = -0.525461797414

  frontier_location_x = 1.79157674951
  frontier_location_y = 3.32061094655
  angle  = calculateRobotPoseOrientationWRTFrontier(local_robot1_current_pose, np.array([frontier_location_x, frontier_location_y]))

  print(angle)

# =========================================================

if __name__ == '__main__':
  try:
      node()
  except rospy.ROSInterruptException:
      pass
