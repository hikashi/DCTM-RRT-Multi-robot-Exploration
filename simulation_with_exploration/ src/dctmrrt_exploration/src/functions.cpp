#include "functions.h"

rdm::rdm() {i=time(0);}
float rdm::randomize() { i=i+1;  srand (i);  return float(rand())/float(RAND_MAX);}

float Norm(std::vector<float> x1,std::vector<float> x2)
{
  return pow(	(pow((x2[0]-x1[0]),2)+pow((x2[1]-x1[1]),2))	,0.5);
}

float sign(float n)
{
  if (n<0.0){
    return -1.0;
  }
  else{
    return 1.0;
  }
}


// returns the node in V closest to x (used to pick the RRT node to extend from)
std::vector<float> Nearest(  std::vector< std::vector<float>  > V, std::vector<float>  x){

  float min=Norm(V[0],x);
  int min_index;
  float temp;

  for (int j=0;j<V.size();j++){
    temp=Norm(V[j],x);
    if (temp<=min){
      min=temp;
      min_index=j;
    }
  }

  return V[min_index];
}



// moves from x_nearest towards x_rand, capped at step size eta
std::vector<float> Steer(  std::vector<float> x_nearest , std::vector<float> x_rand, float eta){
  std::vector<float> x_new;

  if (Norm(x_nearest,x_rand)<=eta){
    x_new=x_rand;
  }
  else{
    float m=(x_rand[1]-x_nearest[1])/(x_rand[0]-x_nearest[0]);

    x_new.push_back(  (sign(x_rand[0]-x_nearest[0]))* (   sqrt( (pow(eta,2)) / ((pow(m,2))+1) )   )+x_nearest[0] );
    x_new.push_back(  m*(x_new[0]-x_nearest[0])+x_nearest[1] );

    if(x_rand[0]==x_nearest[0]){
    x_new[0]=x_nearest[0];
    x_new[1]=x_nearest[1]+eta;
    }
  }
  return x_new;
}

std::vector<signed char> squareAreaCheck(std::vector<signed char> data, int index, int width, int distance)
{
  std::vector<signed char> dataOutList;
  for(int j=(-1*distance); j<(distance+1); j=j+1){
    for(int i=index+(width*j)-distance; i<(index+(width*j)+distance); i=i+1){
      if(i < data.size()){
        dataOutList.push_back(data[int(i)]);
      }
    }
  }
  return dataOutList;
}


// returns the occupancy value (100 occupied, -1 unknown, 0 free) of the grid cell at Xp
int gridValue(nav_msgs::OccupancyGrid &mapData,std::vector<float> Xp)
{
  float resolution=mapData.info.resolution;
  float Xstartx=mapData.info.origin.position.x;
  float Xstarty=mapData.info.origin.position.y;

  float width=mapData.info.width;
  std::vector<signed char> Data=mapData.data;

  float indx=(  floor((Xp[1]-Xstarty)/resolution)*width)+( floor((Xp[0]-Xstartx)/resolution) );
  int out;
  out=Data[int(indx)];

  return out;
}

// steps from xnear to xnew in resolution-sized increments; returns 1 if the path is free,
// 0 if it crosses an occupied cell, -1 if it runs into unknown space (xnew is clipped to where it stopped)
int ObstacleFree(std::vector<float> xnear, std::vector<float> &xnew, nav_msgs::OccupancyGrid mapsub)
{
  float rez=float(mapsub.info.resolution)*.2;
  float stepz=int(ceil(Norm(xnew,xnear))/rez);

  std::vector<float> xi=xnear;
  int obs=0;
  int unk=0;

  geometry_msgs::Point p;
  for (int c=0;c<stepz;c++){
    xi=Steer(xi,xnew,rez);
    if (gridValue(mapsub,xi) > 80){
      obs=1;
    }
    if (gridValue(mapsub,xi) ==-1){
      unk=1;
      break;
    }
  }
  int out=0;
  xnew=xi;
  if (unk==1){
    out=-1;
  }
  if (obs==1){
    out=0;
  }
  if (obs!=1 && unk!=1){
    out=1;
  }
  return out;
}

























