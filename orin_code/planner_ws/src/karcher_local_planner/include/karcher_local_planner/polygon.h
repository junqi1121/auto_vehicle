#ifndef POLYGON_H_
#define POLYGON_H_

#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/matrix.h"

#include <vector>
#include <boost/geometry.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>

#define MIN(x, y) (x <= y ? x : y)
#define MAX(x, y) (x >= y ? x : y)

namespace bg = boost::geometry; 
typedef bg::model::d2::point_xy<double> point_xy;

class Polygon
{
public:
    std::vector<Waypoint> points;

    static bool polygonsIntersect(const Polygon& a,const Polygon& b)
    {
        std::vector<point_xy> points;
        for(int i = 0; i < a.points.size(); i++)
        {
            points.emplace_back(point_xy(a.points[i].x, a.points[i].y));
        }
        bg::model::polygon<point_xy> poly1;
        bg::assign_points(poly1, points);
        
        points.clear();
        for(int i = 0; i < b.points.size(); i++)
        {
            points.emplace_back(point_xy(b.points[i].x, b.points[i].y));
        }
        bg::model::polygon<point_xy> poly2;
        bg::assign_points(poly2, points);

        return bg::intersects(poly1, poly2);
    }

    static bool BoxInsidePolygon(const Polygon& polygon,const BoxObstacle& b)
    {
        const clock_t begin_time = clock();

        std::vector<point_xy> points;
        for(int i = 0; i < polygon.points.size(); i++)
        {
            points.emplace_back(point_xy(polygon.points[i].x, polygon.points[i].y));
        }
        bg::model::polygon<point_xy> poly1;
        bg::assign_points(poly1, points);
        
        Mat3 rotationMat(b.heading-M_PI_2);
        Mat3 translationMat(b.x, b.y);

        Waypoint bottom_left;
        bottom_left.x = -b.width/2.0;
        bottom_left.y = -b.length/2.0;

        Waypoint bottom_right; 
        bottom_right.x = b.width/2.0;
        bottom_right.y = -b.length/2.0;

        Waypoint top_right;
        top_right.x = b.width/2.0;
        top_right.y = b.length/2.0;

        Waypoint top_left;
        top_left.x = -b.width/2.0;
        top_left.y = b.length/2.0;

        bottom_left = rotationMat*bottom_left;
        bottom_left = translationMat*bottom_left;

        bottom_right = rotationMat*bottom_right;
        bottom_right = translationMat*bottom_right;

        top_right = rotationMat*top_right;
        top_right = translationMat*top_right;

        top_left = rotationMat*top_left;
        top_left = translationMat*top_left;

        points.clear();
        points.emplace_back(point_xy(bottom_left.x, bottom_left.y));
        points.emplace_back(point_xy(bottom_right.x, bottom_right.y));
        points.emplace_back(point_xy(top_right.x, top_right.y));
        points.emplace_back(point_xy(top_left.x, top_left.y));
        points.emplace_back(point_xy(bottom_left.x, bottom_left.y));

        bg::model::polygon<point_xy> poly2;
        bg::assign_points(poly2, points);
        
        // std::cout << "Time elapsed: " << float( clock () - begin_time )/CLOCKS_PER_SEC*pow(10,3) << "ms" << std::endl;

        return bg::intersects(poly1, poly2);
    }
};

#endif  // POLYGON_H_