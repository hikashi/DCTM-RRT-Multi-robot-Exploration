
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


class robot:
    def __init__(self, name, move_base_service, plan_service, global_frame, base_link):
        rospy.loginfo('setting up robot init for robot - ' + name)	
        self.assigned_point = []
        self.goal_history   = []
        self.goal_starttime = []
        self.name = name
        #################################################################
        self.goal  = MoveBaseGoal()
        self.start = PoseStamped()
        self.end   = PoseStamped()
        #################################################################        
        self.global_frame = rospy.get_param('~global_frame', global_frame)
        self.robot_frame = rospy.get_param('~robot_frame', base_link)
        self.plan_service =  rospy.get_param('~plan_service', plan_service)
        self.listener = tf.TransformListener()
        self.listener.waitForTransform(self.global_frame, self.name+'/'+self.robot_frame, rospy.Time(0), rospy.Duration(10.0))
        ###################################################################
        self.total_distance  = 0.0
        self.first_run       = True
        self.movebase_status = 0
        self.statussub = rospy.Subscriber(name + "/move_base/status", GoalStatusArray, self.movebase_status_callback)
        ###################################################################
        cond = 0
        while cond == 0:
            try:
                rospy.loginfo('Waiting for the robot transform')
                (trans, rot) = self.listener.lookupTransform(
                    self.global_frame, self.name+'/'+self.robot_frame, rospy.Time(0))
                cond = 1
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                cond == 0
                rospy.sleep(0.06)
        #####################################################################
        self.position = array([trans[0], trans[1]])
        self.rotation = array([rot[0], rot[1], rot[2], rot[3]])
        self.previous_x = 0.0
        self.previous_y = 0.0
        self.assigned_point = self.position
        print('--- waiting for the move_base service - %s' %(self.name+move_base_service))
        self.client = actionlib.SimpleActionClient('/' + self.name + move_base_service, MoveBaseAction)
        self.client.wait_for_server()
        print('--- done waiting for the move_base service - %s' %(self.name+move_base_service))
        self.goal.target_pose.header.frame_id = self.global_frame
        self.goal.target_pose.header.stamp    = rospy.Time.now()
        ######################################################################
        print('--- waiting for the plan service -%s' %('/' + self.name+self.plan_service))
        rospy.wait_for_service(self.name+self.plan_service)
        self.make_plan = rospy.ServiceProxy(self.name+self.plan_service, GetPlan)
        print('--- done waiting for the plan service -%s' %('/' + self.name+self.plan_service))

        self.start.header.frame_id = self.global_frame
        self.end.header.frame_id   = self.global_frame
        print('done setting up the robot')
        #######################################################################

    # tracks the robot's move_base goal status (PENDING=0, ACTIVE=1, PREEMPTED=2,
    # SUCCEEDED=3, ABORTED=4, REJECTED=5, PREEMPTING=6, RECALLING=7, RECALLED=8)
    def movebase_status_callback(self, data):
        if len(data.status_list) > 0:
            self.movebase_status = max([status.status for status in data.status_list])

    def get_movebase_status(self):
        return self.movebase_status

    def getDistanceTraveled(self):
        return self.total_distance

    def getPosition(self, quad=False):
        cond    = 0
        while cond == 0:
            try:
                (trans, rot) = self.listener.lookupTransform(self.global_frame, self.name+'/'+self.robot_frame, rospy.Time(0))
                cond = 1
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                cond = 0
                rospy.sleep(0.05)
        self.position = array([trans[0], trans[1]])
        self.rotation = array([rot[0], rot[1], rot[2], rot[3]])
        if not quad:
            return self.position
        else:
            return self.position, self.rotation

    def transformPointToRobotFrame(self, trans, quadData=None):
        while not rospy.is_shutdown():
            try:
                point = PoseStamped()
                t = self.listener.getLatestCommonTime(self.name + '/' + self.robot_frame, self.global_frame)
                point.header.frame_id = self.global_frame
                point.pose.position.x = trans[0]
                point.pose.position.y = trans[1]
                if quadData is None:
                    point.pose.orientation.w = 1.0
                else:
                    point.pose.orientation.w = quadData[3]
                transformed = self.listener.transformPose(self.name + '/' + self.robot_frame, point)
                if quadData is None:
                    return (transformed.pose.position.x, transformed.pose.position.y)
                else:
                    return (transformed.pose.position.x, transformed.pose.position.y), \
                        (transformed.pose.orientation.x, transformed.pose.orientation.y, transformed.pose.orientation.z, transformed.pose.orientation.w)
            except (tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
                pass
    
    def sendGoalTransformed(self, point, quadData=None):
        if quadData is None:
            transform_point = self.transformPointToRobotFrame(point)
            self.goal.target_pose.pose.position.x = transform_point[0]
            self.goal.target_pose.pose.position.y = transform_point[1]
            self.goal.target_pose.pose.orientation.w = 1.0
        else:
            transform_point, transformed_rot = self.transformPointToRobotFrame(point, quadData)
            self.goal.target_pose.pose.position.x = transform_point[0]
            self.goal.target_pose.pose.position.y = transform_point[1]
            self.goal.target_pose.pose.orientation.x = 0.0
            self.goal.target_pose.pose.orientation.y = 0.0
            self.goal.target_pose.pose.orientation.z = transformed_rot[2]
            self.goal.target_pose.pose.orientation.w = transformed_rot[3]
            
        self.client.send_goal(self.goal)
        self.goal_history.append(array(point))
        self.assigned_point = array(point)
        
        
    def sendGoal(self, point, quadData=None):
        if quadData is None:
            self.goal.target_pose.pose.position.x = point[0]
            self.goal.target_pose.pose.position.y = point[1]
            self.goal.target_pose.pose.orientation.w = 1.0
        else:
            self.goal.target_pose.pose.position.x = point[0]
            self.goal.target_pose.pose.position.y = point[1]
            self.goal.target_pose.pose.orientation.x = 0.0
            self.goal.target_pose.pose.orientation.y = 0.0
            self.goal.target_pose.pose.orientation.z = quadData[2]
            self.goal.target_pose.pose.orientation.w = quadData[3]
            
        self.client.send_goal(self.goal)    
        self.goal_history.append(array(point))
        self.assigned_point = array(point)

    # stops the robot by sending its current position as the goal, rather than calling move_base's cancel
    def cancelGoal(self, noQuadFlag=False):
        if noQuadFlag:
            point = self.getPosition()
            self.goal.target_pose.pose.position.x = point[0]
            self.goal.target_pose.pose.position.y = point[1]
            self.goal.target_pose.pose.orientation.w = 1.0
        else:
            point, quadData = self.getPosition(quad=True)
            self.goal.target_pose.pose.position.x = point[0]
            self.goal.target_pose.pose.position.y = point[1]
            self.goal.target_pose.pose.orientation.x = 0.0
            self.goal.target_pose.pose.orientation.y = 0.0
            self.goal.target_pose.pose.orientation.z = quadData[2]
            self.goal.target_pose.pose.orientation.w = quadData[3]

        self.client.send_goal(self.goal)


    def getState(self):
        return self.client.get_state()

    def makePlan(self, start, end):
        self.start.pose.position.x = start[0]
        self.start.pose.position.y = start[1]
        self.end.pose.position.x = end[0]
        self.end.pose.position.y = end[1]
        start = self.listener.transformPose(self.name+'/map', self.start)
        end = self.listener.transformPose(self.name+'/map', self.end)
        plan = self.make_plan(start=start, goal=end, tolerance=0.3) # tolerance is in meters
        return plan.plan.poses
    
    def setGoalHistory(self, point):
        self.goal_history.append(point)

    def getGoalHistory(self):
        return self.goal_history

    def setGoalStartTime(self, startTime):
        self.goal_starttime.append(startTime)

    def getGoalStartTime(self):
        return self.goal_starttime

    # path distance from the robot's current position to endPts, sampling every jumpStep poses
    def return_distance_from_end(self, endPts, jumpStep =4):
        poses = self.makePlan(self.position, endPts)
        distance = 0.0
        if len(poses) > 10:
            for i in range(1,len(poses), jumpStep):
                first_point = poses[i].pose.position
                second_point = poses[i-1].pose.position
                distance+=((first_point.x-second_point.x)**2+(first_point.y-second_point.y)**2)**0.5
        else:
            for i in range(1,len(poses), 1):
                first_point = poses[i].pose.position
                second_point = poses[i-1].pose.position
                distance+=((first_point.x-second_point.x)**2+(first_point.y-second_point.y)**2)**0.5

        return distance

    def return_distance_two_points(self, startPts, endPts, jumpStep=5):
        poses = self.makePlan(startPts, endPts)
        distance = 0.0
        if len(poses) > 10:
            for i in range(1,len(poses), jumpStep):
                first_point = poses[i].pose.position
                second_point = poses[i-1].pose.position
                distance+=((first_point.x-second_point.x)**2+(first_point.y-second_point.y)**2)**0.5
        else:
            for i in range(1,len(poses), 1):
                first_point = poses[i].pose.position
                second_point = poses[i-1].pose.position
                distance+=((first_point.x-second_point.x)**2+(first_point.y-second_point.y)**2)**0.5

        return distance    

# ________________________________________________________________________________