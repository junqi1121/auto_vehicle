#include "karcher_local_planner/planner_helpers.h"

int PlannerHelpers::getClosestNextWaypointIndex(const std::vector<Waypoint>& path, const Waypoint& current_pos)
{   
    double d = 0, min_d = DBL_MAX;
    int min_index = 0;

    for(int i = 0; i < path.size(); i++)
    {
        d = distance2points(path[i], current_pos);
        
        if(d < min_d)
        {
            min_index = i;
            min_d = d;
        }
    }

    double heading = atan2((path[min_index].y - current_pos.y), (path[min_index].x - current_pos.x));
    double angle = fabs(current_pos.heading - heading);
    angle = fmin(2 * M_PI - angle, angle);

    if (angle > M_PI_2)
    {
        min_index++;
    }

    return min_index;
}

int PlannerHelpers::getClosestNextWaypointIndex(const std::deque<Waypoint>& path, const VehicleState& state)
{   
    double d = 0, min_d = DBL_MAX;
    int min_index = 0;

    for(int i = 0; i < path.size(); i++)
    {
        d = distance2points(path[i], state);
        
        if(d < min_d)
        {
            min_index = i;
            min_d = d;
        }
    }

    double heading = atan2((path[min_index].y - state.y), (path[min_index].x - state.x));
    double angle = fabs(state.yaw - heading);
    angle = fmin(2 * M_PI - angle, angle);

    if (angle > M_PI_2)
    {
        min_index++;
    }

    return min_index;
}

void PlannerHelpers::fixPathDensity(std::vector<Waypoint> &path, const double& path_density)
{
    if(path.size() == 0 || path_density == 0) return;

    double d = 0, a = 0;
    double margin = path_density * 0.01;
    double remaining = 0;
    int num_points = 0;
    std::vector<Waypoint> fixed_path;
    fixed_path.push_back(path[0]);
    for(int start_index = 0, end_index = 1; end_index < path.size(); )
    {
        d += hypot(path[end_index].x - path[end_index-1].x, path[end_index].y - path[end_index-1].y) + remaining;
        a = atan2(path[end_index].y - path[start_index].y, path[end_index].x - path[start_index].x);

        if(d < path_density - margin ) // downsample
        {
            end_index++;
            remaining = 0;
        }
        else if(d > (path_density + margin)) // upsample
        {
            Waypoint new_wp = path[start_index];
            num_points = d / path_density;
            for(int k = 0; k < num_points; k++)
            {
                new_wp.x = new_wp.x + path_density * cos(a);
                new_wp.y = new_wp.y + path_density * sin(a);
                fixed_path.push_back(new_wp);
            }
            remaining = d - num_points * path_density;
            start_index++;
            path[start_index] = new_wp;
            d = 0;
            end_index++;
        }
        else
        {
            d = 0;
            remaining = 0;
            fixed_path.push_back(path[end_index]);
            end_index++;
            start_index = end_index - 1;
        }
    }

    path = fixed_path;
}

void PlannerHelpers::fixPathDensity(std::deque<Waypoint> &path, const double& path_density)
{
    if(path.size() == 0 || path_density == 0) return;

    double d = 0, a = 0;
    double margin = path_density * 0.01;
    double remaining = 0;
    int num_points = 0;
    std::deque<Waypoint> fixed_path;
    fixed_path.push_back(path[0]);
    for(int start_index = 0, end_index = 1; end_index < path.size(); )
    {
        d += hypot(path[end_index].x - path[end_index-1].x, path[end_index].y - path[end_index-1].y) + remaining;
        a = atan2(path[end_index].y - path[start_index].y, path[end_index].x - path[start_index].x);

        if(d < path_density - margin ) // downsample
        {
            end_index++;
            remaining = 0;
        }
        else if(d > (path_density + margin)) // upsample
        {
            Waypoint new_wp = path[start_index];
            num_points = d / path_density;
            for(int k = 0; k < num_points; k++)
            {
                new_wp.x = new_wp.x + path_density * cos(a);
                new_wp.y = new_wp.y + path_density * sin(a);
                fixed_path.push_back(new_wp);
            }
            remaining = d - num_points * path_density;
            start_index++;
            path[start_index] = new_wp;
            d = 0;
            end_index++;
        }
        else
        {
            d = 0;
            remaining = 0;
            fixed_path.push_back(path[end_index]);
            end_index++;
            start_index = end_index - 1;
        }
    }

    path = fixed_path;
}

void PlannerHelpers::smoothPath(std::vector<Waypoint> &path, const double& smooth_tolerance, const double& smooth_data_weight, const double& smooth_weight)
{
    if (path.size() <= 2 ) return;

    std::vector<Waypoint> smoothed_path = path;

    double change = smooth_tolerance;
    double xtemp, ytemp;
    int nIterations = 0;

    while (change >= smooth_tolerance)
    {
        change = 0.0;
        for(int i = 1; i < path.size()-1; i++)
        {
            xtemp = smoothed_path[i].x;
            ytemp = smoothed_path[i].y;

            smoothed_path[i].x += smooth_data_weight * (path[i].x - smoothed_path[i].x);
            smoothed_path[i].y += smooth_data_weight * (path[i].y - smoothed_path[i].y);

            smoothed_path[i].x += smooth_weight * (smoothed_path[i-1].x + smoothed_path[i+1].x - (2.0 * smoothed_path[i].x));
            smoothed_path[i].y += smooth_weight * (smoothed_path[i-1].y + smoothed_path[i+1].y - (2.0 * smoothed_path[i].y));

            change += fabs(xtemp - smoothed_path[i].x);
            change += fabs(ytemp - smoothed_path[i].y);
        }
        nIterations++;
    }
    path = smoothed_path;
}

void PlannerHelpers::calculateHeadings(std::vector<Waypoint> &path)
{
    if(path.size() < 2) return;

    if(path.size() == 2)
    {
        path[0].heading = atan2(path[1].y - path[0].y, path[1].x - path[0].x);
        path[1].heading = path[0].heading;
    }

    path[0].heading = atan2(path[1].y - path[0].y, path[1].x - path[0].x);
    
    for(int j = 1; j < path.size()-1; j++)
    {
        path[j].heading = atan2(path[j+1].y - path[j].y, path[j+1].x - path[j].x);
    }

    int j = (int)path.size()-1;

    path[j].heading = path[j-1].heading;
    
    for(int j = 0; j < path.size()-1; j++)
    {
        if(path[j].x == path[j+1].x && path[j].y == path[j+1].y)
            path[j].heading = path[j+1].heading;
    }
}

void PlannerHelpers::calculateCurvatures(std::vector<Waypoint>& path)
{
    if(path.size() < 5) return;

    for(int j = 2; j < path.size()-2; j++)
    {
        path[j].curvature = getCurvature(path[j-2], path[j-1], path[j], path[j+1], path[j+2]);
    }
    int j = path.size()-1;

    path[0].curvature = path[2].curvature;
    path[1].curvature = path[2].curvature;
    path[j].curvature = path[j-2].curvature;
    path[j-1].curvature = path[j-2].curvature;
}

void PlannerHelpers::fixHeadings(std::deque<Waypoint> &path)
{
    if(path.size() < 2) return;

    if(path.size() == 2)
    {
        path[0].heading = atan2(path[1].y - path[0].y, path[1].x - path[0].x);
        path[1].heading = path[0].heading;
    }

    path[0].heading = atan2(path[1].y - path[0].y, path[1].x - path[0].x);
    
    for(int j = 1; j < path.size()-1; j++)
    {
        path[j].heading = atan2(path[j+1].y - path[j].y, path[j+1].x - path[j].x);
    }

    int j = (int)path.size()-1;

    path[j].heading = path[j-1].heading;
    
    for(int j = 0; j < path.size()-1; j++)
    {
        if(path[j].x == path[j+1].x && path[j].y == path[j+1].y)
            path[j].heading = path[j+1].heading;
    }
}

void PlannerHelpers::fixCurvatures(std::deque<Waypoint> &path)
{
    if(path.size() < 5) return;

    for(int j = 2; j < path.size()-2; j++)
    {
        path[j].curvature = getCurvature(path[j-2], path[j-1], path[j], path[j+1], path[j+2]);
    }

    int j = path.size()-1;

    path[0].curvature = path[2].curvature;
    path[1].curvature = path[2].curvature;
    path[j].curvature = path[j-2].curvature;
    path[j-1].curvature = path[j-2].curvature;
}

void PlannerHelpers::smoothSpeedProfile(std::deque<Waypoint>& path, const double& smooth_tolerance, const double& smooth_data_weight, const double& smooth_weight)
{
    if(path.size() <= 1) return;

    std::deque<Waypoint> new_path = path;

    double change = smooth_tolerance;
    double xtemp;
    int nIterations = 0;

    while (change >= smooth_tolerance)
    {
        change = 0.0;
        for(int i = 1; i < path.size()-1; i++)
        {
            xtemp = new_path[i].speed;

            new_path[i].speed += smooth_data_weight * (path[i].speed - new_path[i].speed);
            new_path[i].speed += smooth_weight * (new_path[i-1].speed + new_path[i+1].speed - (2.0 * new_path[i].speed));

            change += fabs(xtemp - new_path[i].speed);
        }
        nIterations++;
    }
    path = new_path;
}

double PlannerHelpers::angleBetweenTwoAnglesPositive(const double& a1, const double& a2)
{
    double diff = a1 - a2;
    if(diff < 0)
        diff = a2 - a1;

    if(diff > M_PI)
        diff = 2.0 * M_PI - diff;

    return diff;
}

double PlannerHelpers::unifyAngleRange(const double& angle)
{
    double new_angle = angle;
    while (new_angle > M_PI)
    {
        new_angle -= 2 * M_PI;
    }
    while (new_angle < -M_PI)
    {
        new_angle += 2 * M_PI;
    }
    return new_angle;
}

double PlannerHelpers::limitWithinRange(double value, const double lower_bound, const double upper_bound)
{
    value = fmax(value, lower_bound);
    value = fmin(value, upper_bound);
    return value;
}

double PlannerHelpers::getCurvature(const Waypoint& a, const Waypoint& b, const Waypoint& c, const Waypoint& d, const Waypoint& e)
{
    double cum_dist = 0;
    cum_dist += distance2points(a, b);
    cum_dist += distance2points(b, c);
    cum_dist += distance2points(c, d);
    cum_dist += distance2points(d, e);

    // double heading_diff = fabs(a.heading - e.heading);
    double heading_diff = unifyAngleRange(a.heading - e.heading);

    return heading_diff/cum_dist;
}

bool PlannerHelpers::getRelativeInfo(const std::vector<Waypoint>& path, const Waypoint& current_pos, RelativeInfo& info)
{
    if(path.size() < 2) return false;

    Waypoint p0, p1;
    if(path.size() == 2)
    {
        p0 = path[0];
        p1.x = (path[0].x+path[1].x)/2.0;
        p1.y = (path[0].y+path[1].y)/2.0;
        p1.heading = path[0].heading;
        info.front_index = 1;
        info.back_index = 0;
    }
    else
    {
        info.front_index = PlannerHelpers::getClosestNextWaypointIndex(path, current_pos);

        if(info.front_index > 0)
            info.back_index = info.front_index - 1;
        else
            info.back_index = 0;

        if(info.front_index == 0)
        {
            p0 = path[info.front_index];
            p1 = path[info.front_index+1];
        }
        else if(info.front_index > 0 && info.front_index < path.size()-1)
        {
            p0 = path[info.front_index-1];
            p1 = path[info.front_index];
        }
        else
        {
            p0 = path[info.front_index-1];
            p1.x = (p0.x+path[info.front_index].x)/2.0;
            p1.y = (p0.y+path[info.front_index].y)/2.0;
            p1.heading = p0.heading;
        }
    }

    Waypoint prevWP = p0;
    Mat3 rotationMat(-p0.heading);
    Mat3 translationMat(-current_pos.x, -current_pos.y);
    Mat3 invRotationMat(p0.heading);
    Mat3 invTranslationMat(current_pos.x, current_pos.y);

    p0 = translationMat*p0;
    p0 = rotationMat*p0; 
    p1 = translationMat*p1;
    p1 = rotationMat*p1;

    double m = (p1.y-p0.y)/(p1.x-p0.x);
    info.perp_distance = p1.y - m*p1.x; // solve for x = 0

    if(std::isnan(info.perp_distance) || std::isinf(info.perp_distance)) info.perp_distance = 0;

    info.perp_point = p0;
    info.perp_point.x = 0; // on the same y axis of the car
    info.perp_point.y = info.perp_distance; //perp distance between the car and the trajectory

    info.perp_point = invRotationMat * info.perp_point;
    info.perp_point = invTranslationMat * info.perp_point;

    return true;
}
