#ifndef STRUCT_DEFS_H_
#define STRUCT_DEFS_H_

#include <vector>

typedef struct  
{
    double x;
    double y;
    double heading;
    double speed;
    double curvature;
    double left_width;
    double right_width;
    double wp_speed;
    int id;
} Waypoint;

typedef struct
{
    double x;
    double y;
    double heading;
    double width;
    double length;
    double vx;
    double vy; 
} BoxObstacle;

typedef struct  
{
    double x;
    double y;
    double yaw;
    double v;
} VehicleState;

typedef struct  
{
    double delta; // steering angle
    double a;     // acceleration
} ActuatorState;

typedef struct 
{
    int front_index;
    int back_index;
    double perp_distance;
    Waypoint perp_point;
} RelativeInfo;

typedef struct
{
    int index;
    int relative_index;
    double distance_from_center;
    double center_cost;       // 0 to 1
    double transition_cost;   // 0 to 1
    double curvature_cost;    // 0 to 1
    double cost;
    bool bBlocked;
} PathCost;

#endif  // STRUCT_DEFS_H_