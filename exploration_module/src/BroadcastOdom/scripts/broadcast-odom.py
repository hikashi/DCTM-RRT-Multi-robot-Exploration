#!/usr/bin/env python3

import rospy
from std_msgs.msg import Header
from nav_msgs.msg  import Odometry
from geometry_msgs.msg import Pose, Twist, PointStamped
import numpy as np

first_run     = False
updateTrigger = False

def odomCallback(data):
    global lastTwist, lastPose, sigDistance, updateTrigger, first_run
    if first_run == True:
        lastPose      = data.pose
        lastTwist     = data.twist
        updateTrigger = True
    x = data.pose.pose.position.x
    y = data.pose.pose.position.y
    # only re-broadcast once the robot has moved more than sigDistance since the last update
    current_diff = np.sqrt(((x - lastPose.pose.position.x)*(x - lastPose.pose.position.x)) + ((y - lastPose.pose.position.y)*(y - lastPose.pose.position.y)))
    if current_diff >= sigDistance:
        lastPose      = data.pose
        lastTwist     = data.twist
        updateTrigger = True
    first_run = False


def node():
    global lastTwist, lastPose, sigDistance, updateTrigger, first_run
    rospy.init_node('odom-broadcast', anonymous=False)
    rateHz             = rospy.get_param('~rate', 1.0)
    sigDistance        = rospy.get_param('~significant_distance', 2.0)
    robotName          = rospy.get_param('~robotName', 'robot2')
    odom_topic         = rospy.get_param('~odom_topic', '/robot2/odom')
    remapTopic         = rospy.get_param('~remap_topic', 'robot_position')
    temporalUpdateRate = rospy.get_param('~temporalUpdateRate', 0.5)

    rate               = rospy.Rate(rateHz)
    sub                = rospy.Subscriber(odom_topic, Odometry, odomCallback)
    remapBroadcast     = rospy.Publisher(remapTopic, PointStamped, queue_size=10)
    first_run      = True
    lastTwist      = Twist()
    lastPose       = Pose()

    # broadcast either when the position changed significantly, or at least every temporalUpdateRate seconds
    nextBroadcastTime = rospy.get_rostime().secs + temporalUpdateRate
    while not rospy.is_shutdown():
        if updateTrigger or rospy.get_rostime().secs > nextBroadcastTime:
            currentPosition = PointStamped()
            header          = Header()
            header.stamp    = rospy.Time.now()
            header.frame_id = robotName  # identify the source robot without needing a full tf frame
            try:
                currentPosition.header  = header
                currentPosition.point.x = lastPose.pose.position.x
                currentPosition.point.y = lastPose.pose.position.y
                currentPosition.point.z = lastPose.pose.position.z
                remapBroadcast.publish(currentPosition)
            except Exception as e:
                rospy.logwarn("broadcast-odom: failed to publish position: %s (lastPose=%s)", e, lastPose)
            updateTrigger = False
            nextBroadcastTime = rospy.get_rostime().secs + temporalUpdateRate
        rate.sleep()


if __name__ == '__main__':
    try:
        node()
    except rospy.ROSInterruptException:
        pass
