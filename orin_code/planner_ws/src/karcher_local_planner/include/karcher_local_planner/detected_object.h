#ifndef DETECTED_OBJECT_H_
#define DETECTED_OBJECT_H_

#include <vector>
#include "karcher_local_planner/struct_defs.h"
#include "karcher_local_planner/polygon.h"

typedef struct
{
    Polygon convex_hull;
    std::vector<double> velocity;
} DetectedObject;

#endif // DETECTED_OBJECT_H_