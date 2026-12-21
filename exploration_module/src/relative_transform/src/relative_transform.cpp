#include "ros/ros.h"
#include "std_msgs/String.h"
#include "tf/tf.h"


// --------------------------------------------------------------------------
//robot1_initial_pose: initial position of the robot1 (global)
//robot2_initial_pose: initial position of the robot2 (global)
//local_robot1_initial_pose: local position of the robot1 at initialization 
//local_robot2_initial_pose: local position of the robot2 at initialization 
//local_robot1_current_pose: local position of the robot1 at current time
//local_robot2_current_pose: local position of the robot2 at current time 
//return: relative pose of robot2 with respect to robot1
geometry_msgs::Pose computeRelativePose(geometry_msgs::Pose robot1_initial_pose,
geometry_msgs::Pose robot2_initial_pose,
geometry_msgs::Pose local_robot1_initial_pose,
geometry_msgs::Pose local_robot2_initial_pose,
geometry_msgs::Pose local_robot1_current_pose,
geometry_msgs::Pose local_robot2_current_pose)
// --------------------------------------------------------------------------
{

tf::Pose robot1_initial_tf_pose;
tf::Pose robot2_initial_tf_pose;
tf::Pose local_robot1_initial_tf_pose;
tf::Pose local_robot2_initial_tf_pose;
tf::Pose local_robot1_current_tf_pose;
tf::Pose local_robot2_current_tf_pose;

geometry_msgs::Pose robot2_wrt_robot1_pose;


tf::poseMsgToTF(robot1_initial_pose, robot1_initial_tf_pose);
tf::poseMsgToTF(robot2_initial_pose, robot2_initial_tf_pose);
tf::poseMsgToTF(local_robot1_initial_pose, local_robot1_initial_tf_pose);
tf::poseMsgToTF(local_robot2_initial_pose, local_robot2_initial_tf_pose);
tf::poseMsgToTF(local_robot1_current_pose, local_robot1_current_tf_pose);
tf::poseMsgToTF(local_robot2_current_pose, local_robot2_current_tf_pose);


tf::Pose global_robot1_pose_tf=(local_robot1_initial_tf_pose.inverse()*local_robot1_current_tf_pose)*robot1_initial_tf_pose;
tf::Pose global_robot2_pose_tf=(local_robot2_initial_tf_pose.inverse()*local_robot2_current_tf_pose)*robot2_initial_tf_pose;

tf::Pose robot2_wrt_robot1_pose_tf=global_robot1_pose_tf.inverse()*global_robot2_pose_tf;


tf::poseTFToMsg(robot2_wrt_robot1_pose_tf, robot2_wrt_robot1_pose);

return robot2_wrt_robot1_pose;
}


// --------------------------------------------------------------------------
//robot1_initial_pose: initial position of the robot1 (global)
//robot2_initial_pose: initial position of the robot2 (global)
//local_robot2_initial_pose: local position of the robot2 at initialization 
//local_robot2_current_pose: local position of the robot2 at current time 
//return: relative pose of robot2 with respect to robot1 frame
geometry_msgs::Pose computeRelativePoseLocalframe(geometry_msgs::Pose robot1_initial_pose,
geometry_msgs::Pose robot2_initial_pose,
geometry_msgs::Pose local_robot1_initial_pose,
geometry_msgs::Pose local_robot2_initial_pose,
geometry_msgs::Pose local_robot2_current_pose)

// --------------------------------------------------------------------------
{

tf::Pose robot1_initial_tf_pose;
tf::Pose robot2_initial_tf_pose;
tf::Pose local_robot1_initial_tf_pose;
tf::Pose local_robot2_initial_tf_pose;
tf::Pose local_robot2_current_tf_pose;


geometry_msgs::Pose robot2_wrt_robot1_frame;

tf::poseMsgToTF(robot1_initial_pose, robot1_initial_tf_pose);
tf::poseMsgToTF(robot2_initial_pose, robot2_initial_tf_pose);
tf::poseMsgToTF(local_robot1_initial_pose, local_robot1_initial_tf_pose);
tf::poseMsgToTF(local_robot2_initial_pose, local_robot2_initial_tf_pose);
tf::poseMsgToTF(local_robot2_current_pose, local_robot2_current_tf_pose);

//relative pose between two robots at initialization
tf::Pose relative_initial_robot12=robot1_initial_tf_pose.inverse()*robot2_initial_tf_pose;


//relative pose of robot2 in its own local
tf::Pose relative_pose_robot2_local=local_robot2_initial_tf_pose.inverse()*local_robot2_current_tf_pose;

//connect the two
tf::Pose robot2_wrt_robot1_frame_tf=relative_initial_robot12*relative_pose_robot2_local*local_robot1_initial_tf_pose;


tf::poseTFToMsg(robot2_wrt_robot1_frame_tf, robot2_wrt_robot1_frame);

return robot2_wrt_robot1_frame;
}




// --------------------------------------------------------------------------
int main(int argc, char **argv)
// --------------------------------------------------------------------------
{

// demo: poses default to the origin; only orientation is set below
geometry_msgs::Pose robot1_initial_pose;
geometry_msgs::Pose robot2_initial_pose;
geometry_msgs::Pose local_robot1_initial_pose;
geometry_msgs::Pose local_robot2_initial_pose;
geometry_msgs::Pose local_robot1_current_pose;
geometry_msgs::Pose local_robot2_current_pose;

//quaternion must be normalized (w=1 means no rotation)
robot1_initial_pose.orientation.w=1;
robot2_initial_pose.orientation.w=1;
local_robot1_initial_pose.orientation.w=1;
local_robot2_initial_pose.orientation.w=1;
local_robot1_current_pose.orientation.w=1;
local_robot2_current_pose.orientation.w=1;

geometry_msgs::Pose relative;
std::cout<<robot1_initial_pose<<std::endl;
std::cout<<robot2_initial_pose<<std::endl;
relative = computeRelativePoseLocalframe(robot1_initial_pose,robot2_initial_pose,local_robot1_initial_pose,local_robot2_initial_pose,local_robot2_current_pose);
std::cout<<relative<<std::endl;
return 0;

}
