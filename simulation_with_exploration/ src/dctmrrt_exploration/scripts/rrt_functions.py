#!/usr/bin/env python3
import rospy
import numpy as np
from geometry_msgs.msg import Point
import time 

class rdm():
    def __init__(self):
        i = int(time.time())

    def randomize():
        i += 1
        return(random.seed(i))
        

def norm(input1, input2):
    '''
    this function generate the norm given two numpy array
    '''
    return(np.power((np.power(input1[:,0]-input2[:,0],2)+\
        np.power(input1[:,1]-input2[:,1],2)),0.5))

def sign(input):
    '''
    returns the sign of a number as +1.0 or -1.0
    '''
    if input < 0.0:
        return -1.0
    else:
        return 1.0

def nearest(V,x):
    '''
    provide nearest function for the data to check whether it is near or far away
    '''
    minNormValue = norm(V[0], x)
    minIndex     = 0
    for i in range(0, len(V)):
        tempValue = norm(V[i],x)
        if tempValue <= minNormValue:
            minNormValue = tempValue
            minIndex = i
    return V[minIndex]

def steer(x_nearest, x_rand, eta):
    # move from x_nearest towards x_rand by at most eta (RRT tree-extension step)
    x_new = []
    if norm(x_nearest, x_rand)<=eta:
        x_new=x_rand.copy()
    else:
        m = (x_rand[1]-x_nearest[1])/(x_rand[0]-x_nearest[0])
        x_new.append((sign(x_rand[0]-x_nearest[0]))*\
            (np.sqrt(np.power(eta,2)/(np.power(m,2)+1))) +\
             x_nearest[0])
        x_new.append( m*(x_new[0]-x_nearest[0])+x_nearest[1])

        if x_rand[0] == x_nearest[0]:
            x_new[0] = x_nearest[0]
            x_new[1] = x_nearest[1]+eta
    return x_new

def gridValue(mapData, Xp):
    resolution = mapData.info.resolution
    map_Ori_X  = mapData.info.origin.position.x
    map_Ori_Y  = mapData.info.origin.position.y
    width      = mapData.info.width
    map_data   = mapData.data

    indx = (np.floor((Xp[1]-map_Ori_Y)/resolution)*width) + \
        (np.floor((Xp[0]-map_Ori_X)/resolution))
    return(mapData[int(indx)])

def obstacleFree(xnear, xnew, mapsub):
    # returns 1 if the segment xnear->xnew is clear, 0 if obstructed, -1 if it enters unknown space
    resolution = mapsub.info.resolution*0.2
    step       = int(np.cell(norm(xnew,xnear))/resolution)

    xi = xnear
    obs = 0 
    unk = 0 

    pointData = Point()
    for i in range(0, step):
        if gridValue(mapsub,xi) > 80:
            obs = 1
        if gridValue(mapsub,xi) == -1:
            unk = 1
            break
    out = 0
    if unk == 1:
        out = -1
    if obs == 1:
        out = 0
    if obs != 1 and unk != 1:
        out = 1
    return out