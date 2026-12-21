#ifndef functions_H
#define functions_H
#include "ros/ros.h"
#include <vector>
#include <stdlib.h>
#include <time.h>
#include <math.h>
#include "nav_msgs/OccupancyGrid.h"
#include "geometry_msgs/Point.h"
#include "visualization_msgs/Marker.h"

// generates random floating point numbers
class rdm{
int i;
public:
rdm();
float randomize();
};

float Norm( std::vector<float> , std::vector<float> );

float sign(float );

std::vector<float> Nearest(  std::vector< std::vector<float>  > , std::vector<float> );

std::vector<float> Steer(  std::vector<float>, std::vector<float>, float );

// returns a copy of data with all cells within distance of index masked out, used to blank an already-claimed frontier region
std::vector<signed char> squareAreaCheck(std::vector<signed char> data, int index, int width, int distance);

int gridValue(nav_msgs::OccupancyGrid &,std::vector<float>);

int ObstacleFree(std::vector<float> , std::vector<float> & , nav_msgs::OccupancyGrid);
#endif
