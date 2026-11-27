#include "karcher_local_planner/collision_detector.h"
#include <karcher_local_planner/axle_path.hpp>
#include <karcher_local_planner/front_path_connector.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
double angleDifference(double a, double b)
{
    return std::atan2(std::sin(a-b), std::cos(a-b));
}

std::string frameName(std::string frame)
{
    while (!frame.empty() && frame.front() == '/') frame.erase(0, 1);
    return frame;
}
}

bool CollisionDetector::fresh(const Clock::time_point& received, const ros::Time& stamp,
                              double timeout) const
{
    if (received == Clock::time_point{}) return false;
    const double arrival_age = std::chrono::duration<double>(Clock::now()-received).count();
    if (arrival_age < 0.0 || arrival_age > timeout) return false;
    // Headerless steering and unstamped messages use their receive time.
    if (stamp.isZero()) return true;
    const double stamp_age = (ros::Time::now()-stamp).toSec();
    return stamp_age >= -0.1 && stamp_age <= timeout;
}

bool CollisionDetector::preparePath(const nav_msgs::Path& input, nav_msgs::Path& output)
{
    output = nav_msgs::Path();
    const std::string frame = frameName(input.header.frame_id);
    if (frame.empty() || input.poses.size() < 2) return false;
    try
    {
        geometry_msgs::TransformStamped transform;
        if (frame != map_frame_)
        {
            transform = tf_buffer.lookupTransform(map_frame_, frame, ros::Time(0));
            if (!fresh(Clock::now(), transform.header.stamp, tf_timeout_)) return false;
        }
        output.header = input.header;
        output.header.frame_id = map_frame_;
        for (const auto& input_pose : input.poses)
        {
            if (!input_pose.header.frame_id.empty() && frameName(input_pose.header.frame_id) != frame)
                return false;
            geometry_msgs::PoseStamped pose = input_pose;
            if (!std::isfinite(pose.pose.position.x) || !std::isfinite(pose.pose.position.y) ||
                !std::isfinite(pose.pose.position.z)) return false;
            // Geometry defines path heading; recorded 3D pose rotations are unused.
            pose.pose.orientation = geometry_msgs::Quaternion();
            pose.pose.orientation.w = 1.0;
            if (frame != map_frame_)
            {
                geometry_msgs::PoseStamped mapped;
                tf2::doTransform(pose, mapped, transform);
                pose = mapped;
            }
            pose.header.frame_id = map_frame_;
            pose.pose.position.z = 0.0;
            if (!output.poses.empty())
            {
                const auto& previous = output.poses.back().pose.position;
                if (std::hypot(pose.pose.position.x-previous.x, pose.pose.position.y-previous.y) < 1e-6)
                    continue;
            }
            output.poses.push_back(pose);
        }
        return output.poses.size() >= 2;
    }
    catch (const std::exception& ex)
    {
        ROS_WARN_THROTTLE(2.0, "Cannot transform route: %s", ex.what());
        return false;
    }
}

void CollisionDetector::localPathCallback(const nav_msgs::Path::ConstPtr& path)
{
    local_path_received_ = Clock::now();
    if (!preparePath(*path, local_path_)) local_path_.poses.clear();
}

void CollisionDetector::globalPathCallback(const nav_msgs::Path::ConstPtr& path)
{
    global_path_received_ = Clock::now();
    nav_msgs::Path converted;
    if (!preparePath(*path, converted))
    {
        global_path_.poses.clear();
        global_progress_valid_ = false;
        return;
    }
    bool same = converted.poses.size() == global_path_.poses.size();
    for (size_t i = 0; same && i < converted.poses.size(); ++i)
    {
        const auto& a = converted.poses[i].pose.position;
        const auto& b = global_path_.poses[i].pose.position;
        same = std::hypot(a.x-b.x, a.y-b.y) < 1e-4;
    }
    if (!same) global_progress_valid_ = false;
    global_path_ = std::move(converted);
}

bool CollisionDetector::projectOnPath(const nav_msgs::Path& path, double x, double y,
    double heading, size_t begin, size_t end, PathProjection& projection) const
{
    if (path.poses.size() < 2) return false;
    double best = std::numeric_limits<double>::infinity();
    end = std::min(end, path.poses.size()-1);
    for (size_t i = begin; i < end; ++i)
    {
        const auto& a = path.poses[i].pose.position;
        const auto& b = path.poses[i+1].pose.position;
        const double dx = b.x-a.x, dy = b.y-a.y;
        const double squared_length = dx*dx+dy*dy;
        if (squared_length < 1e-12) continue;
        const double tangent = std::atan2(dy, dx);
        if (std::abs(angleDifference(tangent, heading)) >= M_PI_2) continue;
        const double u = std::max(0.0, std::min(1.0, ((x-a.x)*dx+(y-a.y)*dy)/squared_length));
        const double px = a.x+u*dx, py = a.y+u*dy;
        const double distance = std::hypot(x-px, y-py);
        // A small heading preference disambiguates close crossing segments.
        const double score = distance + 0.05*std::abs(angleDifference(tangent, heading));
        if (score < best)
        {
            best = score;
            projection.segment = i;
            projection.x = px;
            projection.y = py;
            projection.heading = tangent;
            projection.distance = distance;
        }
    }
    return std::isfinite(best);
}

bool CollisionDetector::appendPrediction(double x, double y, double heading, double horizon)
{
    const Waypoint start = predicted_path_.back();
    const double s0 = predicted_distances_.back();
    const double distance = std::hypot(x-start.x, y-start.y);
    const double turn = angleDifference(heading, start.heading);
    if (distance < 1e-9 && std::abs(turn) < 1e-9) return true;
    const double length = std::min(distance, std::max(0.0, horizon-s0));
    const double ratio = distance > 1e-9 ? length/distance : 1.0;
    // Also sample rotation, including a heading change at an identical position.
    const int count = std::max(1, static_cast<int>(std::ceil(std::max(
        length/path_sample_distance_, std::abs(turn)*ratio/(use_grid_ ? 0.025 : 0.05)))));
    if (predicted_path_.size() + static_cast<size_t>(count) > 10000) return false;
    for (int i = 1; i <= count; ++i)
    {
        const double u = ratio*static_cast<double>(i)/count;
        Waypoint point{};
        point.x = start.x + u*(x-start.x);
        point.y = start.y + u*(y-start.y);
        point.heading = start.heading + u*turn;
        predicted_path_.push_back(point);
        predicted_distances_.push_back(s0+u*distance);
    }
    return distance-length < 1e-6;
}

bool CollisionDetector::appendRoute(const nav_msgs::Path& path,
    const PathProjection& projection, double horizon)
{
    const Waypoint start=predicted_path_.back();
    const double remaining=std::max(0.0,horizon-predicted_distances_.back());
    if (remaining<1e-6) return false; // Horizon already covered, as before.
    const bool initial=predicted_path_.size()==1;
    const double heading=initial ? std::atan2(start.y-measured_rear_.y,start.x-measured_rear_.x) : start.heading;
    const preview::Pose front{{start.x,start.y},heading};
    const preview::Point forward{std::cos(heading),std::sin(heading)};

    // Keep the selected branch, beginning at its nearest projection, but NEVER
    // drive the prediction to that projection. Join a forward point instead.
    // Bound the helper's input to the required horizon plus its join search.
    std::vector<preview::Pose> reference{{{projection.x,projection.y},projection.heading}};
    const double window=remaining+front_join_search_distance_+2*path_sample_distance_;
    double route_length=0;
    bool reached_end=projection.segment+1>=path.poses.size();
    for (std::size_t i=projection.segment+1;i<path.poses.size();++i)
    {
        reached_end=i+1==path.poses.size();
        const auto& position=path.poses[i].pose.position;
        const preview::Point point{position.x,position.y};
        const auto delta=point-reference.back().p;
        const double step=preview::norm(delta);
        if (step<0.001) continue;
        route_length+=step;
        reference.push_back({point,std::atan2(delta.y,delta.x)});
        if (reference.size()>10000) throw std::runtime_error("forward route reference exceeds point budget");
        if (route_length>=window) break;
    }
    const auto endpoint=reference.back();
    // At a very short final tail, keep the actual footprint and only append
    // an endpoint that is ahead. A just-passed goal must not invent a reverse
    // movement or require a full one-metre connector beyond the saved route.
    if (reached_end && route_length<0.04 &&
        preview::norm(endpoint.p-front.p)<=path_sample_distance_)
    {
        if (preview::dot(endpoint.p-front.p,forward)>1e-8 &&
            !appendPrediction(endpoint.p.x,endpoint.p.y,endpoint.heading,horizon)) return false;
        return true;
    }
    if (reference.size()<2) throw std::runtime_error("no forward route geometry remains");
    // Short saved/committed tails use a shorter forward join; ordinary routes
    // retain the same 1 m join / 4 m search used by rollout generation.
    const double join=reached_end ? std::min(front_join_distance_,route_length/3) : front_join_distance_;
    const double search=reached_end ? std::max(join,std::min(front_join_search_distance_,route_length)) :
                                      front_join_search_distance_;
    const double spacing=std::max(0.01,std::min({0.10,path_sample_distance_,route_length/4}));
    const auto connection=preview::connectFrontToRollout(reference,front,join,search,spacing,10000);
    // The current measured footprint is already the first sample. Check every
    // translated connector sample and the untouched route tail, with no gap.
    for (std::size_t i=1;i<connection.poses.size();++i)
    {
        const auto& point=connection.poses[i];
        if (!appendPrediction(point.p.x,point.p.y,point.heading,horizon)) return false;
        if (predicted_distances_.back()>=horizon-1e-6) return false;
    }
    return reached_end;
}

bool CollisionDetector::buildPathPrediction(double horizon)
{
    const bool local_ok = local_path_.poses.size() >= 2 &&
        fresh(local_path_received_, local_path_.header.stamp, path_timeout_);
    const bool global_ok = global_path_.poses.size() >= 2 &&
        fresh(global_path_received_, global_path_.header.stamp, path_timeout_);
    // A selected-path hold must never silently fall back to the original route.
    if (require_local_path_ && !local_ok) return false;
    if (!local_ok && !global_ok) return false;

    PathProjection local_projection, global_projection;
    const bool matched_local = local_ok && projectOnPath(local_path_, current_state_.x,
        current_state_.y, current_state_.yaw, 0, local_path_.poses.size()-1, local_projection) &&
        local_projection.distance <= max_path_deviation_;
    if (require_local_path_ && !matched_local) return false;

    bool matched_global = false, projected_global = false;
    if (global_ok)
    {
        size_t begin = 0, end = global_path_.poses.size()-1;
        if (global_progress_valid_)
        {
            begin = std::min(global_progress_, global_path_.poses.size()-2);
            double distance = 0.0;
            while (begin > 0 && distance < 3.0)
            {
                const auto& a = global_path_.poses[begin].pose.position;
                const auto& b = global_path_.poses[begin-1].pose.position;
                distance += std::hypot(a.x-b.x, a.y-b.y);
                --begin;
            }
            end = global_progress_;
            distance = 0.0;
            while (end+1 < global_path_.poses.size() && distance < progress_search_distance_)
            {
                const auto& a = global_path_.poses[end].pose.position;
                const auto& b = global_path_.poses[end+1].pose.position;
                distance += std::hypot(a.x-b.x, a.y-b.y);
                ++end;
            }
        }
        const double x = matched_local ? local_projection.x : current_state_.x;
        const double y = matched_local ? local_projection.y : current_state_.y;
        const double yaw = matched_local ? local_projection.heading : current_state_.yaw;
        projected_global = projectOnPath(global_path_, x, y, yaw, begin, end, global_projection);
        matched_global = projected_global &&
            global_projection.distance <= (matched_local ? 0.5 : max_path_deviation_);
        if (matched_global)
        {
            global_progress_ = global_projection.segment;
            global_progress_valid_ = true;
        }
    }
    if (!matched_local && !matched_global) return false;
    if (!matched_local)
    {
        const bool reached_end = appendRoute(global_path_, global_projection, horizon);
        return predicted_distances_.back() >= horizon-1e-6 || reached_end;
    }

    const bool local_ended = appendRoute(local_path_, local_projection, horizon);
    if (predicted_distances_.back() >= horizon-1e-6) return true;
    if (require_local_path_)
    {
        if (!local_ended) return false;
        // A committed rollout is finite. Check to its end, then extend only if
        // that end actually rejoins a forward part of the original route.
        // Its beginning may be offset from the global route during a bypass.
        if (global_ok && projected_global &&
            global_projection.distance <= max_path_deviation_)
        {
            const Waypoint tail = predicted_path_.back();
            size_t end = global_projection.segment;
            double distance = 0.0;
            const double search_length = predicted_distances_.back()+progress_search_distance_;
            while (end+1 < global_path_.poses.size() && distance < search_length)
            {
                const auto& a = global_path_.poses[end].pose.position;
                const auto& b = global_path_.poses[end+1].pose.position;
                distance += std::hypot(a.x-b.x,a.y-b.y); ++end;
            }
            PathProjection extension;
            if (projectOnPath(global_path_,tail.x,tail.y,tail.heading,
                              global_projection.segment,end,extension) && extension.distance <= 0.5)
            {
                const bool reached_end = appendRoute(global_path_,extension,horizon);
                return predicted_distances_.back() >= horizon-1e-6 || reached_end;
            }
        }
        return true; // No invented straight tail and no replacement global path.
    }
    if (!local_ended || !matched_global) return false;

    // The local message is a moving window. Extend only through an overlapping,
    // forward segment of the same global route; never invent a straight tail.
    const Waypoint tail = predicted_path_.back();
    size_t end = global_projection.segment;
    double distance = 0.0;
    const double search_length = predicted_distances_.back()+progress_search_distance_;
    while (end+1 < global_path_.poses.size() && distance < search_length)
    {
        const auto& a = global_path_.poses[end].pose.position;
        const auto& b = global_path_.poses[end+1].pose.position;
        distance += std::hypot(a.x-b.x, a.y-b.y);
        ++end;
    }
    PathProjection extension;
    if (!projectOnPath(global_path_, tail.x, tail.y, tail.heading,
                       global_projection.segment, end, extension) || extension.distance > 0.5)
        return false;
    const bool reached_end = appendRoute(global_path_, extension, horizon);
    return predicted_distances_.back() >= horizon-1e-6 || reached_end;
}

bool CollisionDetector::buildSteeringPrediction(double horizon)
{
    VehicleState state = current_state_;
    const double speed = std::max(std::abs(state.v), SPEED_THRESHOLD_);
    state.v = state.v < -0.05 ? -speed : speed;
    const double yaw_rate = state.v/WHEELBASE_LENGTH_*std::tan(current_steering_angle_);
    const double dt = std::min({DELTA_T_, path_sample_distance_/speed,
                               (use_grid_ ? 0.025 : 0.05)/std::max(1e-6, std::abs(yaw_rate))});
    while (predicted_distances_.back() < horizon-1e-6 && predicted_path_.size() < 10000)
    {
        const double step = std::min(dt, (horizon-predicted_distances_.back())/speed);
        state.x += step*state.v*std::cos(state.yaw);
        state.y += step*state.v*std::sin(state.yaw);
        state.yaw += step*yaw_rate;
        Waypoint point{};
        point.x = state.x;
        point.y = state.y;
        point.heading = state.yaw;
        predicted_path_.push_back(point);
        predicted_distances_.push_back(predicted_distances_.back()+step*speed);
    }
    return predicted_distances_.back() >= horizon-1e-6;
}

void CollisionDetector::buildAxlePrediction()
{
    if (predicted_path_.empty() || predicted_path_.size()!=predicted_distances_.size())
        throw std::runtime_error("invalid front axle prediction");
    const auto first=predicted_path_.front();
    // Same rear/front association and fixed wheelbase as rollout validation.
    // Route tangents remain available during route construction; only the
    // checked body orientations are replaced after that route is complete.
    preview::AxlePath axles(measured_rear_,{first.x,first.y},WHEELBASE_LENGTH_);
    std::vector<Waypoint> body_path;
    std::vector<double> body_distances;
    Waypoint initial=first; initial.heading=axles.pose().heading;
    body_path.push_back(initial); body_distances.push_back(predicted_distances_.front());
    for (std::size_t i=1;i<predicted_path_.size();++i)
    {
        const auto& from=predicted_path_[i-1];
        const auto& to=predicted_path_[i];
        const double distance=std::hypot(to.x-from.x,to.y-from.y);
        // A change of path tangent at the same XY is not a physical vehicle
        // rotation. Drop these samples instead of sweeping the rectangle there.
        if (distance<1e-9) continue;
        const int samples=std::max(1,static_cast<int>(std::ceil(distance/0.15)));
        for (int sample=1;sample<=samples;++sample)
        {
            const double u=static_cast<double>(sample)/samples;
            const auto body=axles.advance({from.x+u*(to.x-from.x),from.y+u*(to.y-from.y)});
            const auto previous=body_path.back();
            const double previous_distance=body_distances.back();
            const double target_distance=predicted_distances_[i-1]+
                u*(predicted_distances_[i]-predicted_distances_[i-1]);
            const double turn=angleDifference(body.heading,previous.heading);
            const int rotations=std::max(1,static_cast<int>(std::ceil(std::abs(turn)/0.025)));
            if (body_path.size()+rotations>10000)
                throw std::runtime_error("paired-axle prediction exceeds sampling budget");
            for (int j=1;j<=rotations;++j)
            {
                const double t=static_cast<double>(j)/rotations;
                Waypoint pose{};
                pose.x=previous.x+t*(body.p.x-previous.x);
                pose.y=previous.y+t*(body.p.y-previous.y);
                pose.heading=previous.heading+t*turn;
                body_path.push_back(pose);
                body_distances.push_back(previous_distance+t*(target_distance-previous_distance));
            }
        }
    }
    predicted_path_.swap(body_path);
    predicted_distances_.swap(body_distances);
}

Polygon CollisionDetector::footprint(const Waypoint& pose) const
{
    Polygon polygon;
    const double side = VEHICLE_WIDTH_/2.0+LATERAL_SAFETY_MARGIN_;
    const double front = (VEHICLE_LENGTH_-WHEELBASE_LENGTH_)/2.0+2.0*SAFETY_MARGIN_;
    const double back = (VEHICLE_LENGTH_+WHEELBASE_LENGTH_)/2.0+BACK_SAFETY_MARGIN_;
    // Coordinates relative to front_link, matching the existing collision box.
    for (const auto& corner : std::vector<std::pair<double,double>>{
             {front, side}, {front, -side}, {-back, -side}, {-back, side}, {front, side}})
    {
        Waypoint point{};
        point.x = pose.x+corner.first*std::cos(pose.heading)-corner.second*std::sin(pose.heading);
        point.y = pose.y+corner.first*std::sin(pose.heading)+corner.second*std::cos(pose.heading);
        polygon.points.push_back(point);
    }
    return polygon;
}

void CollisionDetector::publishState(int state)
{
    collision_data_ = state;
    std_msgs::Int16 message;
    message.data = state;
    collision_data_pub_.publish(message);
}

namespace {
// Locate a display point inside the actual rectangle/obstacle overlap, rather
// than at the vehicle reference or at a possibly external occupied-cell centre.
bool overlapDisplayPoint(const Polygon& body,const Polygon& obstacle,geometry_msgs::Point& point)
{
    using preview::Point;
    const auto converted=[](const Polygon& polygon) {
        std::vector<Point> result;
        for (const auto& p:polygon.points) result.push_back({p.x,p.y});
        if (result.size()>1 && preview::norm(result.front()-result.back())<1e-9) result.pop_back();
        return result;
    };
    const auto clip=converted(body);
    auto output=converted(obstacle);
    if (clip.size()<3 || output.size()<3) return false;
    const auto cross=[](Point a,Point b) { return a.x*b.y-a.y*b.x; };
    double area=0;
    for (std::size_t i=0;i<clip.size();++i) area+=cross(clip[i],clip[(i+1)%clip.size()]);
    if (std::abs(area)<1e-12) return false;
    const double sign=area>0 ? 1.0 : -1.0;
    for (std::size_t i=0;i<clip.size() && !output.empty();++i) {
        const Point a=clip[i],edge=clip[(i+1)%clip.size()]-a;
        const auto distance=[&](Point p) { return sign*cross(edge,p-a); };
        const auto input=output; output.clear();
        Point previous=input.back(); double dp=distance(previous);
        for (const auto current:input) {
            const double dc=distance(current);
            if ((dp>=-1e-9)!=(dc>=-1e-9) && std::abs(dp-dc)>1e-12)
                output.push_back(previous+(current-previous)*preview::clamp(dp/(dp-dc),0,1));
            if (dc>=-1e-9) output.push_back(current);
            previous=current; dp=dc;
        }
    }
    if (output.empty()) return false;
    Point centre;
    for (const auto p:output) centre=centre+p;
    centre=centre*(1.0/output.size());
    if (!preview::finite(centre)) return false;
    point.x=centre.x; point.y=centre.y;
    return true;
}
}

void CollisionDetector::publishPredictionMarkers(int collision_index, bool valid)
{
    visualization_msgs::MarkerArray output;
    const ros::Time stamp=ros::Time::now();
    const auto make=[&](const std::string& name,int type) {
        visualization_msgs::Marker m;
        m.header.frame_id=map_frame_; m.header.stamp=stamp;
        m.ns=name; m.id=0; m.type=type; m.action=visualization_msgs::Marker::ADD;
        m.pose.orientation.w=1.0; m.lifetime=ros::Duration(0.5);
        m.color.g=1.0; m.color.a=1.0;
        return m;
    };
    const auto remove=[&](const std::string& name) {
        auto m=make(name,visualization_msgs::Marker::LINE_STRIP);
        m.action=visualization_msgs::Marker::DELETE; output.markers.push_back(m);
    };
    const auto outline=[&](const std::string& name,const Polygon& polygon,double width,double z) {
        auto m=make(name,visualization_msgs::Marker::LINE_STRIP); m.scale.x=width;
        for (const auto& vertex:polygon.points) {
            geometry_msgs::Point p; p.x=vertex.x; p.y=vertex.y; p.z=z; m.points.push_back(p);
        }
        if (!m.points.empty()) m.points.push_back(m.points.front());
        output.markers.push_back(m);
    };
    if (!valid)
    {
        // Red also means unavailable prediction. Never retain an old contact
        // or invent an unchecked forward trajectory when the inputs are bad.
        for (const std::string& name:{"footprints","first_collision","checked_path","blocking_cell","collision_points"})
            remove(name);
        geometry_msgs::PolygonStamped current;
        current.header.frame_id=map_frame_; current.header.stamp=stamp;
        const bool pose_valid=odom_flag_ && fresh(odom_received_,pose_stamp_,tf_timeout_) &&
            std::isfinite(current_state_.x) && std::isfinite(current_state_.y) && std::isfinite(current_state_.yaw);
        if (pose_valid) {
            Waypoint actual{}; actual.x=current_state_.x; actual.y=current_state_.y;
            actual.heading=std::atan2(actual.y-measured_rear_.y,actual.x-measured_rear_.x);
            const auto body=footprint(actual);
            outline("virtual_bumper",body,bumper_line_width_,visualization_z_+bumper_height_offset_);
            for (const auto& vertex:body.points) {
                geometry_msgs::Point32 p; p.x=vertex.x; p.y=vertex.y;
                p.z=visualization_z_+bumper_height_offset_; current.polygon.points.push_back(p);
            }
            auto reason=make("prediction_fault",visualization_msgs::Marker::TEXT_VIEW_FACING);
            reason.pose.position.x=current_state_.x; reason.pose.position.y=current_state_.y;
            reason.pose.position.z=visualization_z_+0.8; reason.scale.z=0.35;
            reason.color.r=1.0; reason.color.g=0.8; reason.text=last_decision_reason_;
            output.markers.push_back(reason);
        } else {
            remove("virtual_bumper"); remove("prediction_fault");
        }
        virtual_bumper_rviz_pub_.publish(current);
        prediction_markers_pub_.publish(output);
        return;
    }
    remove("prediction_fault");
    auto bumper=make("virtual_bumper",visualization_msgs::Marker::LINE_STRIP);
    bumper.scale.x=bumper_line_width_; bumper.color.b=0.1;
    for (const auto& vertex:virtual_bumper_outline_.points) {
        geometry_msgs::Point p; p.x=vertex.x; p.y=vertex.y;
        p.z=visualization_z_+bumper_height_offset_; bumper.points.push_back(p);
    }
    if (!bumper.points.empty()) bumper.points.push_back(bumper.points.front());
    output.markers.push_back(bumper);
    // Clear legacy predicted-footprint boxes from RViz.
    remove("footprints");
    auto path=make("checked_path",visualization_msgs::Marker::LINE_STRIP);
    path.scale.x=0.05; path.color.g=0.8; path.color.b=1.0;
    for (const auto& pose:predicted_path_) {
        geometry_msgs::Point p; p.x=pose.x; p.y=pose.y; p.z=visualization_z_; path.points.push_back(p);
    }
    output.markers.push_back(path);
    if (collision_index>=0 && static_cast<std::size_t>(collision_index)<predicted_path_.size()) {
        const auto body=footprint(predicted_path_[collision_index]);
        outline("first_collision",body,0.14,visualization_z_);
        Polygon blocker;
        if (blocking_cell_valid_) {
            for (const auto& vertex:blocking_cell_) {
                Waypoint p{}; p.x=vertex.x; p.y=vertex.y; blocker.points.push_back(p);
            }
        } else if (use_boxes_) {
            for (const auto& object:detected_objects_)
                if (Polygon::polygonsIntersect(body,object.convex_hull)) { blocker=object.convex_hull; break; }
        }
        geometry_msgs::Point contact; contact.z=visualization_z_;
        if (!blocker.points.empty()) outline("blocking_cell",blocker,0.12,visualization_z_);
        else remove("blocking_cell");
        if (overlapDisplayPoint(body,blocker,contact)) {
            auto points=make("collision_points",visualization_msgs::Marker::SPHERE_LIST);
            points.scale.x=points.scale.y=points.scale.z=collision_point_size_;
            points.points.push_back(contact); output.markers.push_back(points);
        } else remove("collision_points");
    } else {
        remove("first_collision"); remove("blocking_cell"); remove("collision_points");
    }
    prediction_markers_pub_.publish(output);
}
