#ifndef PLANNER_HELPERS_H_
#define PLANNER_HELPERS_H_

#include <ros/ros.h>
#include <vector>
#include <math.h>

#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/matrix.h"
#include "karcher_local_planner/polygon.h"
#include "karcher_local_planner/visualization_helpers.h"

#define _USE_MATH_DEFINES
#define RAD2DEG 180 / M_PI
#define distance2points(from , to) sqrt(pow(to.x - from.x, 2) + pow(to.y - from.y, 2))
class PlannerHelpers
{
public:
    PlannerHelpers() {};
    virtual ~PlannerHelpers() {};

    static int getClosestNextWaypointIndex(const std::vector<Waypoint>& path, const Waypoint& current_pos);
    static int getClosestNextWaypointIndex(const std::deque<Waypoint>& path, const VehicleState& state);
    static void fixPathDensity(std::vector<Waypoint> &path, const double& path_density);
    static void fixPathDensity(std::deque<Waypoint> &path, const double& path_density);
    static void smoothPath(std::vector<Waypoint> &path, const double& smooth_tolerance, const double& smooth_data_weight, const double& smooth_weight);
    static void calculateHeadings(std::vector<Waypoint> &path);
    static void calculateCurvatures(std::vector<Waypoint>& path);
    static void fixHeadings(std::deque<Waypoint> &path);
    static void fixCurvatures(std::deque<Waypoint> &path);
    static void smoothSpeedProfile(std::deque<Waypoint>& path, const double& smooth_tolerance, const double& smooth_data_weight, const double& smooth_weight);
    static double angleBetweenTwoAnglesPositive(const double& a1, const double& a2);
    static double unifyAngleRange(const double& angle);
    static double limitWithinRange(double value, const double lower_bound, const double upper_bound);
    static double getCurvature(const Waypoint& a, const Waypoint& b, const Waypoint& c, const Waypoint& d, const Waypoint& e);
    static bool getRelativeInfo(const std::vector<Waypoint>& path, const Waypoint& current_pos, RelativeInfo& info);
};

#endif  /* PLANNER_HELPERS_H_ */