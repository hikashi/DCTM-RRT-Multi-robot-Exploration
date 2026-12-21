#include "ros/ros.h"
#include "std_msgs/String.h"
#include <sstream>
#include <iostream>
#include <string>
#include <vector>
#include "stdint.h"
#include "functions.h"
#include "mtrand.h"


#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/PointStamped.h"
#include "std_msgs/Header.h"
#include "std_msgs/Bool.h"
#include "nav_msgs/MapMetaData.h"
#include "geometry_msgs/Point.h"
#include "visualization_msgs/Marker.h"
#include <tf/transform_listener.h>



// global variables
nav_msgs::OccupancyGrid mapData;
geometry_msgs::PointStamped clickedpoint;
geometry_msgs::PointStamped exploration_goal;
visualization_msgs::Marker points,line;
float xdim,ydim,resolution,Xstartx,Xstarty,init_map_x,init_map_y, maxTraverseLocation;
bool startStopSignal = true;

rdm r; // for generating random numbers

void mapCallBack(const nav_msgs::OccupancyGrid::ConstPtr& msg)
{
mapData=*msg;
}

void rvizCallBack(const geometry_msgs::PointStamped::ConstPtr& msg)
{

geometry_msgs::Point p;  
p.x=msg->point.x;
p.y=msg->point.y;
p.z=msg->point.z;

points.points.push_back(p);

}

void startStopSignalCallback(const std_msgs::Bool::ConstPtr& msg)
{ 
	startStopSignal = msg->data;
}


int main(int argc, char **argv)
{

  unsigned long init[4] = {0x123, 0x234, 0x345, 0x456}, length = 7;
  MTRand_int32 irand(init, length); // 32-bit int generator
  MTRand drand; // double in [0, 1) generator, already init

  ros::init(argc, argv, "free_local_rrt_frontier_detector");
  ros::NodeHandle nh;
  
  // fetching all parameters
  float eta,init_map_x,init_map_y,range, updateRate, maxTraverseLocation;
  std::string map_topic,base_frame_topic, detected_points, explore_start_topic, shape_topic;
  
  std::string ns;
  ns=ros::this_node::getName();

  ros::param::param<float>(ns+"/eta", eta, 0.5);
  ros::param::param<float>(ns+"/maxTraverseLocation", maxTraverseLocation, 60.0);
  ros::param::param<float>(ns+"updateRate", updateRate, 50);
  ros::param::param<std::string>(ns+"/map_topic", map_topic, "/robot_1/map"); 
  ros::param::param<std::string>(ns+"/robot_frame", base_frame_topic, "/robot_1/base_link"); 
  ros::param::param<std::string>(ns+"/detected_points", detected_points, "/robot_1/detected_points"); 
  ros::param::param<std::string>(ns+"/localrrt_shapes", shape_topic, "/robot_1/localrrt_shapes"); 
	ros::param::param<std::string>(ns+"/explore_start_topic", explore_start_topic, "/explore_start");

ros::Subscriber sub= nh.subscribe(map_topic, 100 ,mapCallBack);
ros::Subscriber rviz_sub= nh.subscribe("/clicked_point", 100 ,rvizCallBack);	
ros::Subscriber startSignal_sub= nh.subscribe(explore_start_topic, 100 ,startStopSignalCallback);	

ros::Publisher targetspub = nh.advertise<geometry_msgs::PointStamped>(detected_points, 10);
ros::Publisher pub = nh.advertise<visualization_msgs::Marker>(shape_topic, 10);

ros::Rate rate(updateRate); 
 
 
// wait until map is received, when a map is received, mapData.header.seq will not be < 1  
while (mapData.header.seq<1 or mapData.data.size()<1)  {  ros::spinOnce();  ros::Duration(0.1).sleep();}



//visualizations  points and lines..
points.header.frame_id=mapData.header.frame_id;
line.header.frame_id=mapData.header.frame_id;
points.header.stamp=ros::Time(0);
line.header.stamp=ros::Time(0);
	
points.ns=line.ns = "local_RRT";
points.id = 0;
line.id =1;


points.type = points.POINTS;
line.type=line.LINE_LIST;

//Set the marker action.  Options are ADD, DELETE, and new in ROS Indigo: 3 (DELETEALL)
points.action =points.ADD;
line.action = line.ADD;
points.pose.orientation.w =1.0;
line.pose.orientation.w = 1.0;
line.scale.x =  0.07;
line.scale.y= 0.07;
points.scale.x=0.5; 
points.scale.y=0.5; 

line.color.r =255.0/255.0;
line.color.g= 0.0/255.0;
line.color.b =0.0/255.0;
points.color.r = 255.0/255.0;
points.color.g = 0.0/255.0;
points.color.b = 0.0/255.0;
points.color.a=0.6;
line.color.a = 0.6;
points.lifetime = ros::Duration();
line.lifetime = ros::Duration();

geometry_msgs::Point p;  


while(points.points.size()<1)
{
ros::spinOnce();

pub.publish(points) ;
ros::Duration(0.1).sleep();

}


init_map_x  = abs(mapData.info.origin.position.x * 2)-0.01;
init_map_y  = abs(mapData.info.origin.position.y * 2)-0.01;
Xstartx     = 0.0;
Xstarty     = 0.0;

// seed the initial RRT tree node from the robot's current pose via tf
std::vector< std::vector<float>  > V;
tf::TransformListener listener;
std::vector<float> trans;

tf::StampedTransform tempTransform;
int  temp=0;
while (temp==0){
try{
temp=1;
listener.lookupTransform(map_topic, base_frame_topic , ros::Time(0), tempTransform);
}
catch (tf::TransformException ex){
temp=0;
ros::Duration(0.1).sleep();
}}

trans.push_back(tempTransform.getOrigin().x());
trans.push_back(tempTransform.getOrigin().y());

V.push_back(trans);


std::vector<float> frontiers;
int   i=0;
float extendedValue = 0.0;
float xr,yr;
std::vector<float> x_rand,x_nearest,x_new;


// Main loop
while (ros::ok()){
	if(startStopSignal == true){


		// Sample free
		x_rand.clear();
		xr=(drand()*init_map_x)-(init_map_x*0.5)+Xstartx;
		yr=(drand()*init_map_y)-(init_map_y*0.5)+Xstarty;



		x_rand.push_back( xr ); x_rand.push_back( yr );


		// Nearest
		x_nearest=Nearest(V,x_rand);

		// Steer
		x_new=Steer(x_nearest,x_rand,eta);

		// ObstacleFree    1:free     -1:unknown (frontier region)      0:obstacle
		int checking=ObstacleFree(x_nearest,x_new,mapData);
			// extendedValue tracks how far the tree has grown from the robot's last reset
			// point; once it passes maxTraverseLocation the tree is reset back to the
			// robot's current pose instead of continuing to grow, bounding how far the
			// local search can wander from the robot
			if (extendedValue <= maxTraverseLocation){
				if (checking==-1){
					exploration_goal.header.stamp=ros::Time(0);
					exploration_goal.header.frame_id=mapData.header.frame_id;
					exploration_goal.point.x=x_new[0];
					exploration_goal.point.y=x_new[1];
					exploration_goal.point.z=0.0;
					p.x=x_new[0]; 
					p.y=x_new[1]; 
					p.z=0.0;
						
					points.points.push_back(p);
					pub.publish(points) ;
					targetspub.publish(exploration_goal);
					points.points.clear();
					V.clear();

					tf::StampedTransform transform;
					int  temp=0;
					while (temp==0){
						try{
							temp=1;
							listener.lookupTransform(map_topic, base_frame_topic , ros::Time(0), transform);
						}
						catch (tf::TransformException ex){
							temp=0;
							ros::Duration(0.1).sleep();
							}
					}					
					x_new[0]=transform.getOrigin().x();
					x_new[1]=transform.getOrigin().y();
					V.push_back(x_new);
					line.points.clear();
				}
				else if (checking==1){
					V.push_back(x_new);
					p.x=x_new[0]; 
					p.y=x_new[1]; 
					p.z=0.0;
					line.points.push_back(p);
					p.x=x_nearest[0]; 
					p.y=x_nearest[1]; 
					p.z=0.0;
					line.points.push_back(p);
				}
				extendedValue = extendedValue + eta;
				
			}
			else{
				// traverse limit hit without finding a frontier: reset the tree from the robot's pose
				points.points.clear();
				V.clear();
				tf::StampedTransform transform;
				int  temp=0;
				while (temp==0){
					try{
						temp=1;
						listener.lookupTransform(map_topic, base_frame_topic , ros::Time(0), transform);
					}
					catch (tf::TransformException ex){
						temp=0;
						ros::Duration(0.1).sleep();
						}
				}
				x_new[0]=transform.getOrigin().x();
				x_new[1]=transform.getOrigin().y();
				V.push_back(x_new);
				line.points.clear();
				extendedValue = 0.0;
			}	



		pub.publish(line);  


		ros::spinOnce();
		rate.sleep();
	}
	else{
		ros::spinOnce();
		rate.sleep();

	}
  }
	return 0;
}
