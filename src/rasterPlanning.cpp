#include "rasterPlanning.hpp"

#include <moveit/robot_state/conversions.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <moveit_msgs/srv/get_state_validity.hpp>
#include <optional>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

/* ================================================================
   RASTER PARAMETERS
   All lengths in meters, speeds in m/s, times in seconds.
   ================================================================ */

constexpr double DEFAULT_INDEX_STEP = 0.005;
constexpr double DEFAULT_SCAN_SPEED = 0.10;
constexpr double TRANSFER_PLANNING_TIME = 1.0;
constexpr double SCAN_START_PLANNING_TIME = 3.0;
constexpr int MAX_TRANSFER_PLANS_PER_PIECE = 4;
constexpr double MIN_PATCH_AREA = 1e-4;

// distance between two points along a raster line
constexpr double SAMPLE_DS = 0.001;
// lines start/end this far inside the patch border (ECT edge effect zone)
constexpr double EDGE_MARGIN = 0.005;
// Duration of a min-jerk speed ramp at each end of a scan.
constexpr double RAMP_TIME = 0.5;
// probe tip speed for lift / transfer / lower moves
constexpr double JUMP_SPEED = 0.30;

// neighbouring triangles belong to the same patch if their normals differ less than this
constexpr double PATCH_ANGLE_DEG = 30.0;
// ...and if the triangle normal differs less than this from the patch mean normal
constexpr double PATCH_MAX_DEV_DEG = 30.0;
// false: probe twist fixed relative to the part on every line (round probe)
// true : probe rotated 180 deg on reversed lines, so it always has the same
//        orientation relative to the motion (directional / differential probe)
constexpr bool ROTATE_YAW_ON_REVERSE = false;

/* ---- implementation constants ---- */

// patches whose mean normal z is below this point downwards ("bottom") -> skipped
constexpr double DOWNWARD_NORMAL_Z = -0.9;
// after an unreachable spot, the next restart candidate is this far along the line
constexpr double RESTART_SKIP = 0.005;
// a restart is only kept if it scans at least this many samples
constexpr int MIN_PROGRESS_SAMPLES = 3;
// joint change between two consecutive Cartesian points above this = IK flip
constexpr double MAX_JOINT_STEP = 0.2;           // [rad]
// fraction of the URDF joint velocity limit allowed in re-timed segments
constexpr double JOINT_VEL_SCALE = 0.5;
// minimum time between two trajectory points
constexpr double MIN_DT = 0.001;
constexpr double IK_TIMEOUT = 0.05;
constexpr double DEFAULT_TRANSFER_PAN_LIMIT = M_PI / 2.0;
constexpr double TRANSFER_PAN_DETOUR = 0.35;
constexpr int MAX_IK_GAP_SAMPLES = 5;
constexpr double BRIDGE_POSITION_TOLERANCE = 0.0005;
constexpr double BRIDGE_ORIENTATION_TOLERANCE = 2.0 * M_PI / 180.0;
constexpr double BRIDGE_COLLISION_STEP = 0.02;
constexpr char SHOULDER_PAN[] = "shoulder_pan_joint";
constexpr char WRIST_3[] = "wrist_3_joint";
constexpr double AXIAL_YAW_OPTIONS[] = {0.0, M_PI / 2.0, -M_PI / 2.0, M_PI};

namespace
{

/* ================================================================
   DATA
   ================================================================ */

enum class Zone { EDGE, ROI };

struct SurfacePoint
{
    Eigen::Vector3d p;   // position in base_link
    Eigen::Vector3d n;   // smooth outward surface normal
};

// one connected piece of a raster line, ordered along +u of its patch
struct LinePiece
{
    std::vector<Eigen::Vector3d> pos;   // probe tip positions
    std::vector<Eigen::Vector3d> nrm;   // surface normal at each position
    std::vector<Zone> zone;
};

// one cutting plane; non-convex patches can give several pieces
struct RasterLine
{
    std::vector<LinePiece> pieces;      // sorted along +u
};

struct Patch
{
    int id = 0;
    std::vector<int> triangles;
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();   // area-weighted mean
    double area = 0.0;
    double baseDistance = std::numeric_limits<double>::infinity();
    Eigen::Vector3d u = Eigen::Vector3d::UnitX();       // scan direction
    Eigen::Vector3d v = Eigen::Vector3d::UnitY();       // index direction
    double lineSpacing = 0.0;
    std::vector<RasterLine> lines;                      // ordered along +v
};

struct LogEntry
{
    int patchId;
    int lineId;
    std::string type;
    double tStart;
    double tEnd;
    Eigen::Vector3d p;
    std::string note;
};

struct PatchPlan
{
    int patchId = 0;
    std::vector<Waypoint> waypoints;
    std::vector<LogEntry> log;
    double clock = 0.0;          // duration of everything planned in this patch
    double coveredArea = 0.0;
};

// a planned motion that is not committed yet
struct Segment
{
    moveit_msgs::msg::RobotTrajectory trajectory;
    geometry_msgs::msg::Pose targetPose;
    std::string type;
    std::string note;
};

struct TimingInfo
{
    bool ok = false;
    std::vector<Eigen::Vector3d> tips;   // probe tip of every trajectory point
    std::vector<char> ramp;              // per interval: inside a speed ramp
    std::vector<char> slowed;            // per interval: slowed down by joint limits
};

/* ================================================================
   PLANNER STATE
   ================================================================ */

// robot state at the end of everything planned so far (virtual, robot does not move)
moveit::core::RobotState *virtualState = nullptr;
const moveit::core::JointModelGroup *jointGroup = nullptr;
std::unordered_map<std::string, double> jointVelLimit;
Eigen::Isometry3d workpieceInBase = Eigen::Isometry3d::Identity();
double indexStep = DEFAULT_INDEX_STEP;
double scanSpeed = DEFAULT_SCAN_SPEED;
double standoff = RASTER_DEFAULT_STANDOFF;
double probeLength = PEN_LENGTH;
bool flipNormals = false;
bool noBreak = false;
bool freeYaw = false;
double transferPanLimit = DEFAULT_TRANSFER_PAN_LIMIT;
bool limitShoulderPan = false;
using GetPositionIK = moveit_msgs::srv::GetPositionIK;
std::weak_ptr<rclcpp::Client<GetPositionIK>> ikClient;
using GetStateValidity = moveit_msgs::srv::GetStateValidity;
std::weak_ptr<rclcpp::Client<GetStateValidity>> stateValidityClient;
bool ikServiceFailed = false;

/* ================================================================
   SMALL HELPERS
   ================================================================ */

double seconds(const trajectory_msgs::msg::JointTrajectoryPoint &pt)
{
    return rclcpp::Duration(pt.time_from_start).seconds();
}

double angleDeg(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
{
    return std::acos(std::clamp(a.dot(b), -1.0, 1.0)) * 180.0 / M_PI;
}

unsigned int triVertex(int t, int k)
{
    return mesh->triangles[t * 3 + k];
}

Eigen::Vector3d meshVertex(unsigned int index)
{
    const Eigen::Map<const Eigen::Vector3d> vertex(mesh->vertices + index * 3);
    return workpieceInBase * (0.001 * vertex);
}

Eigen::Vector3d meshTriangleNormal(int t)
{
    const Eigen::Map<const Eigen::Vector3d> normal(mesh->triangle_normals + t * 3);
    const Eigen::Vector3d n = (flipNormals ? -1.0 : 1.0) * workpieceInBase.linear() * normal;
    const double len = n.norm();
    if(!std::isfinite(len) || len < 1e-12)
        return Eigen::Vector3d::Zero();
    return n / len;
}

double triangleArea(int t)
{
    const Eigen::Vector3d a = meshVertex(triVertex(t, 0));
    const Eigen::Vector3d b = meshVertex(triVertex(t, 1));
    const Eigen::Vector3d c = meshVertex(triVertex(t, 2));
    return 0.5 * (b - a).cross(c - a).norm();
}

// Distance from the base_link origin to the nearest point of the triangle.
double triangleBaseDistance(int t)
{
    const Eigen::Vector3d a = meshVertex(triVertex(t, 0));
    const Eigen::Vector3d b = meshVertex(triVertex(t, 1));
    const Eigen::Vector3d c = meshVertex(triVertex(t, 2));
    const Eigen::Vector3d normal = (b - a).cross(c - a);
    if(normal.squaredNorm() > 1e-20)
    {
        const Eigen::Vector3d projected = normal * (a.dot(normal) / normal.squaredNorm());
        if((b - a).cross(projected - a).dot(normal) >= 0.0 &&
           (c - b).cross(projected - b).dot(normal) >= 0.0 &&
           (a - c).cross(projected - c).dot(normal) >= 0.0)
            return projected.norm();
    }

    auto edgeDistance = [](const Eigen::Vector3d &start, const Eigen::Vector3d &end)
    {
        const Eigen::Vector3d edge = end - start;
        if(edge.squaredNorm() == 0.0)
            return start.norm();
        const double fraction = std::clamp(-start.dot(edge) / edge.squaredNorm(), 0.0, 1.0);
        return (start + fraction * edge).norm();
    };
    return std::min({edgeDistance(a, b), edgeDistance(b, c), edgeDistance(c, a)});
}

const char *zoneName(Zone z)
{
    switch(z)
    {
        case Zone::EDGE: return "EDGE";
        default:         return "SCAN";
    }
}

/* ================================================================
   KINEMATICS / POSES
   ================================================================ */

void setVirtualState(const std::vector<double> &positions)
{
    virtualState->setJointGroupPositions(jointGroup, positions);
    virtualState->update();
}

Eigen::Isometry3d forwardKinematics(const std::vector<double> &positions)
{
    moveit::core::RobotState st(*virtualState);
    st.setJointGroupPositions(jointGroup, positions);
    st.update();
    return st.getGlobalLinkTransform("base_link").inverse() * st.getGlobalLinkTransform("tool0");
}

Eigen::Vector3d tipOf(const Eigen::Isometry3d &tool0)
{
    return tool0.translation() + tool0.linear().col(2) * probeLength;
}

Eigen::Isometry3d virtualTool0()
{
    return virtualState->getGlobalLinkTransform("base_link").inverse() *
           virtualState->getGlobalLinkTransform("tool0");
}

geometry_msgs::msg::Pose toPoseMsg(const Eigen::Isometry3d &T)
{
    geometry_msgs::msg::Pose p;
    Eigen::Quaterniond q(T.linear());
    q.normalize();
    p.position.x = T.translation().x();
    p.position.y = T.translation().y();
    p.position.z = T.translation().z();
    p.orientation.x = q.x();
    p.orientation.y = q.y();
    p.orientation.z = q.z();
    p.orientation.w = q.w();
    return p;
}

// tool0 pose that puts the probe tip at `tip`, probe axis = -normal,
// probe x axis = xDir projected onto the surface (constant yaw)
geometry_msgs::msg::Pose toolPoseFor(const Eigen::Vector3d &tip,
                                     const Eigen::Vector3d &normal,
                                     const Eigen::Vector3d &xDir)
{
    const Eigen::Vector3d z = -normal.normalized();
    Eigen::Vector3d x = xDir - xDir.dot(z) * z;
    if(x.norm() < 1e-6)
    {
        x = (std::abs(z.x()) < 0.9) ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
        x -= x.dot(z) * z;
    }
    x.normalize();
    const Eigen::Vector3d y = z.cross(x);

    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear().col(0) = x;
    T.linear().col(1) = y;
    T.linear().col(2) = z;
    // tip = tool0 + z * probeLength
    T.translation() = tip - z * probeLength;
    return toPoseMsg(T);
}

// Reorient about the probe axis, keeping the tool origin and probe tip fixed.
geometry_msgs::msg::Pose axialYawPose(geometry_msgs::msg::Pose target,
                                     const Eigen::Isometry3d &reference, double yaw)
{
    const auto &q = target.orientation;
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d axis = rotation * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d origin(target.position.x, target.position.y, target.position.z);
    const Eigen::Vector3d xDir = Eigen::AngleAxisd(yaw, axis) * reference.linear().col(0);
    return toolPoseFor(origin + probeLength * axis, -axis, xDir);
}

// same orientation, position moved by `offset`
geometry_msgs::msg::Pose shiftedPose(geometry_msgs::msg::Pose p, const Eigen::Vector3d &offset)
{
    p.position.x += offset.x();
    p.position.y += offset.y();
    p.position.z += offset.z();
    return p;
}

// A revolute joint can represent the same pose one turn away. Use the
// nearest representation within its physical joint limits.
void unwrapJointAngles(moveit::core::RobotState &state, const moveit::core::RobotState &reference)
{
    constexpr double turn = 2.0 * M_PI;
    const auto &model = state.getRobotModel();
    for(const auto &name : jointGroup->getVariableNames())
    {
        if(model->getJointOfVariable(name)->getType() != moveit::core::JointModel::REVOLUTE)
            continue;
        const double value = state.getVariablePosition(name);
        const double near = reference.getVariablePosition(name);
        double turns = std::round((near - value) / turn);
        const auto &bounds = model->getVariableBounds(name);
        if(bounds.position_bounded_)
        {
            const double lower = std::ceil((bounds.min_position_ - value) / turn);
            const double upper = std::floor((bounds.max_position_ - value) / turn);
            if(lower > upper)
                continue;
            turns = std::clamp(turns, lower, upper);
        }
        state.setVariablePosition(name, value + turns * turn);
    }
    state.update();
}

std::optional<moveit::core::RobotState> collisionFreeIK(const geometry_msgs::msg::Pose &pose,
                                                       const moveit::core::RobotState &seed)
{
    auto request = std::make_shared<GetPositionIK::Request>();
    auto &ik = request->ik_request;
    ik.group_name = jointGroup->getName();
    ik.ik_link_name = "tool0";
    ik.pose_stamped.header.frame_id = "base_link";
    ik.pose_stamped.pose = pose;
    ik.avoid_collisions = true;
    ik.timeout = rclcpp::Duration::from_seconds(IK_TIMEOUT);
    moveit::core::robotStateToRobotStateMsg(seed, ik.robot_state);

    const auto client = ikClient.lock();
    auto pending = client->async_send_request(request);
    if(pending.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
    {
        client->remove_pending_request(pending);
        RCLCPP_ERROR(node->get_logger(), "MoveIt compute_ik service stopped responding");
        ikServiceFailed = true;
        return std::nullopt;
    }
    const auto response = pending.get();
    if(response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
        return std::nullopt;

    moveit::core::RobotState solution(seed);
    moveit::core::robotStateMsgToRobotState(response->solution, solution);
    unwrapJointAngles(solution, seed);
    if(!solution.satisfiesBounds(jointGroup))
        return std::nullopt;
    return solution;
}

/* ================================================================
   PATCHES
   ================================================================ */

// region growing over the neighbour links built by triangleExtraction()
std::vector<Patch> findPatches()
{
    const int count = static_cast<int>(mesh->triangle_count);
    std::vector<int> patchOf(count, -1);
    std::vector<Patch> patches;

    for(int seed = 0; seed < count; ++seed)
    {
        if(patchOf[seed] != -1)
            continue;

        Patch patch;
        patch.id = static_cast<int>(patches.size());
        Eigen::Vector3d normalSum = Eigen::Vector3d::Zero();
        std::queue<int> open;

        auto add = [&](int t)
        {
            patchOf[t] = patch.id;
            patch.triangles.push_back(t);
            const double a = triangleArea(t);
            patch.area += a;
            normalSum += a * meshTriangleNormal(t);
            open.push(t);
        };

        add(seed);

        while(!open.empty())
        {
            const int t = open.front();
            open.pop();

            const Eigen::Vector3d nt = meshTriangleNormal(t);
            const Eigen::Vector3d mean =
                normalSum.norm() > 1e-12 ? Eigen::Vector3d(normalSum.normalized()) : nt;

            for(int nb : vectorOfTriangles[t]->myNeighbours)
            {
                if(nb < 0 || nb >= count || patchOf[nb] != -1)
                    continue;

                const Eigen::Vector3d nn = meshTriangleNormal(nb);
                if(nn.isZero())
                    continue;
                if(angleDeg(nt, nn) > PATCH_ANGLE_DEG)
                    continue;
                if(angleDeg(mean, nn) > PATCH_MAX_DEV_DEG)
                    continue;

                add(nb);
            }
        }

        patch.normal = normalSum.norm() > 1e-12
            ? Eigen::Vector3d(normalSum.normalized())
            : meshTriangleNormal(seed);
        patches.push_back(patch);
    }

    return patches;
}

// area-weighted vertex normals, only from triangles of this patch
// (so normals do not blend across a sharp edge)
std::unordered_map<unsigned int, Eigen::Vector3d> vertexNormals(const Patch &patch)
{
    std::unordered_map<unsigned int, Eigen::Vector3d> normals;
    for(int t : patch.triangles)
    {
        const Eigen::Vector3d n = meshTriangleNormal(t) * triangleArea(t);
        for(int k = 0; k < 3; ++k)
        {
            auto it = normals.find(triVertex(t, k));
            if(it == normals.end())
                normals.emplace(triVertex(t, k), n);
            else
                it->second += n;
        }
    }
    for(auto &entry : normals)
    {
        if(entry.second.norm() > 1e-12)
            entry.second.normalize();
        else
            entry.second = patch.normal;
    }
    return normals;
}

std::vector<Eigen::Vector3d> patchVertices(const Patch &patch)
{
    std::unordered_set<unsigned int> seen;
    std::vector<Eigen::Vector3d> pts;
    for(int t : patch.triangles)
        for(int k = 0; k < 3; ++k)
            if(seen.insert(triVertex(t, k)).second)
                pts.push_back(meshVertex(triVertex(t, k)));
    return pts;
}

// scan direction = longer side of the minimum-area bounding rectangle;
// on a tie (square) the more horizontal side is used
void choosePatchAxes(Patch &patch)
{
    const Eigen::Vector3d n = patch.normal;
    const Eigen::Vector3d ref =
        (std::abs(n.z()) < 0.9) ? Eigen::Vector3d::UnitZ() : Eigen::Vector3d::UnitX();
    const Eigen::Vector3d e1 = ref.cross(n).normalized();
    const Eigen::Vector3d e2 = n.cross(e1);

    const std::vector<Eigen::Vector3d> pts = patchVertices(patch);

    double bestArea = std::numeric_limits<double>::infinity();
    double bestTheta = 0.0, bestWa = 0.0, bestWb = 0.0;

    for(int step = 0; step < 180; ++step)       // 0 .. 89.5 deg
    {
        const double theta = step * 0.5 * M_PI / 180.0;
        const Eigen::Vector3d a = std::cos(theta) * e1 + std::sin(theta) * e2;
        const Eigen::Vector3d b = -std::sin(theta) * e1 + std::cos(theta) * e2;

        double minA = 1e9, maxA = -1e9, minB = 1e9, maxB = -1e9;
        for(const auto &p : pts)
        {
            minA = std::min(minA, a.dot(p));
            maxA = std::max(maxA, a.dot(p));
            minB = std::min(minB, b.dot(p));
            maxB = std::max(maxB, b.dot(p));
        }

        const double area = (maxA - minA) * (maxB - minB);
        if(area < bestArea - 1e-12)
        {
            bestArea = area;
            bestTheta = theta;
            bestWa = maxA - minA;
            bestWb = maxB - minB;
        }
    }

    const Eigen::Vector3d axisA = std::cos(bestTheta) * e1 + std::sin(bestTheta) * e2;
    const Eigen::Vector3d axisB = -std::sin(bestTheta) * e1 + std::cos(bestTheta) * e2;

    Eigen::Vector3d u;
    const bool tie = std::abs(bestWa - bestWb) <= 0.01 * std::max(bestWa, bestWb);
    if(!tie)
    {
        u = (bestWa > bestWb) ? axisA : axisB;
    }
    else
    {
        const double za = std::abs(axisA.z());
        const double zb = std::abs(axisB.z());
        if(std::abs(za - zb) > 1e-3)
            u = (za < zb) ? axisA : axisB;
        else
            u = (std::abs(axisA.x()) >= std::abs(axisB.x())) ? axisA : axisB;
    }

    // canonical sign (has no effect on the scan, the start corner is chosen later)
    if(u.x() < -1e-9 || (std::abs(u.x()) <= 1e-9 && u.y() < 0.0))
        u = -u;

    patch.u = u;
    patch.v = n.cross(u);
}

/* ================================================================
   RASTER LINES
   ================================================================ */

// intersects the patch with the plane  v . p = c,
// returns the intersection as connected polylines
std::vector<std::vector<SurfacePoint>> slicePatch(
    const Patch &patch,
    const std::unordered_map<unsigned int, Eigen::Vector3d> &normals,
    double c)
{
    using Key = std::pair<unsigned int, unsigned int>;   // mesh edge (sorted vertex ids)

    std::map<Key, SurfacePoint> points;
    std::vector<std::pair<Key, Key>> segments;

    for(int t : patch.triangles)
    {
        unsigned int idx[3];
        double d[3];
        bool positive[3];
        for(int k = 0; k < 3; ++k)
        {
            idx[k] = triVertex(t, k);
            d[k] = patch.v.dot(meshVertex(idx[k])) - c;
            positive[k] = d[k] >= 0.0;      // a vertex on the plane counts as positive
        }

        if(positive[0] == positive[1] && positive[1] == positive[2])
            continue;

        std::vector<Key> crossing;
        for(int k = 0; k < 3; ++k)
        {
            const int a = k, b = (k + 1) % 3;
            if(positive[a] == positive[b])
                continue;

            unsigned int ia = idx[a], ib = idx[b];
            double da = d[a], db = d[b];
            if(ia > ib)
            {
                std::swap(ia, ib);
                std::swap(da, db);
            }

            const Key key(ia, ib);
            if(points.find(key) == points.end())
            {
                const double s = da / (da - db);    // signs differ -> no division by zero
                SurfacePoint sp;
                sp.p = meshVertex(ia) + s * (meshVertex(ib) - meshVertex(ia));
                Eigen::Vector3d nrm = (1.0 - s) * normals.at(ia) + s * normals.at(ib);
                sp.n = (nrm.norm() > 1e-9) ? Eigen::Vector3d(nrm.normalized()) : patch.normal;
                points.emplace(key, sp);
            }
            crossing.push_back(key);
        }

        if(crossing.size() == 2)
            segments.emplace_back(crossing[0], crossing[1]);
    }

    // chain the segments through their shared mesh edges
    std::map<Key, std::vector<int>> incident;
    for(int i = 0; i < static_cast<int>(segments.size()); ++i)
    {
        incident[segments[i].first].push_back(i);
        incident[segments[i].second].push_back(i);
    }

    std::vector<bool> used(segments.size(), false);
    std::vector<std::vector<SurfacePoint>> polylines;

    auto walk = [&](const Key &start)
    {
        std::vector<SurfacePoint> line;
        line.push_back(points.at(start));
        Key cur = start;
        while(true)
        {
            int next = -1;
            for(int s : incident[cur])
            {
                if(!used[s])
                {
                    next = s;
                    break;
                }
            }
            if(next < 0)
                break;
            used[next] = true;
            cur = (segments[next].first == cur) ? segments[next].second : segments[next].first;
            line.push_back(points.at(cur));
        }
        if(line.size() >= 2)
            polylines.push_back(line);
    };

    // open polylines first (start at an end point), then closed loops
    for(const auto &entry : incident)
        if(entry.second.size() == 1 && !used[entry.second[0]])
            walk(entry.first);
    for(std::size_t i = 0; i < segments.size(); ++i)
        if(!used[i])
            walk(segments[i].first);

    return polylines;
}

std::vector<SurfacePoint> resample(const std::vector<SurfacePoint> &in, double ds)
{
    std::vector<SurfacePoint> pts;
    for(const auto &p : in)
        if(pts.empty() || (p.p - pts.back().p).norm() > 1e-9)
            pts.push_back(p);
    if(pts.size() < 2)
        return {};

    std::vector<double> s(pts.size(), 0.0);
    for(std::size_t i = 1; i < pts.size(); ++i)
        s[i] = s[i - 1] + (pts[i].p - pts[i - 1].p).norm();
    const double L = s.back();

    std::vector<SurfacePoint> out;
    const int n = static_cast<int>(std::floor(L / ds));
    std::size_t seg = 0;
    for(int k = 0; k <= n; ++k)
    {
        const double target = k * ds;
        while(seg + 2 < pts.size() && s[seg + 1] < target)
            ++seg;
        const double len = s[seg + 1] - s[seg];
        const double a = std::clamp(len > 0.0 ? (target - s[seg]) / len : 0.0, 0.0, 1.0);

        SurfacePoint sp;
        sp.p = (1.0 - a) * pts[seg].p + a * pts[seg + 1].p;
        sp.n = ((1.0 - a) * pts[seg].n + a * pts[seg + 1].n).normalized();
        out.push_back(sp);
    }
    if(L - n * ds > 1e-6)
        out.push_back(pts.back());
    return out;
}

// Orient the line along +u and offset each probe tip along the local normal.
LinePiece buildPiece(std::vector<SurfacePoint> pts, const Eigen::Vector3d &u)
{
    LinePiece piece;
    if(pts.size() < 2)
        return piece;

    if((pts.back().p - pts.front().p).dot(u) < 0.0)
        std::reverse(pts.begin(), pts.end());

    std::vector<double> s(pts.size(), 0.0);
    for(std::size_t i = 1; i < pts.size(); ++i)
        s[i] = s[i - 1] + (pts[i].p - pts[i - 1].p).norm();
    const double length = s.back();
    if(length <= 2.0 * EDGE_MARGIN)
        return piece;

    for(std::size_t i = 0; i < pts.size(); ++i)
    {
        const bool edge = s[i] < EDGE_MARGIN || s[i] > length - EDGE_MARGIN;
        piece.pos.push_back(pts[i].p + standoff * pts[i].n);
        piece.nrm.push_back(pts[i].n);
        piece.zone.push_back(edge ? Zone::EDGE : Zone::ROI);
    }
    return piece;
}

// First and last line EDGE_MARGIN inside the border, spacing <= indexStep.
void buildPatchLines(Patch &patch)
{
    auto logger = rclcpp::get_logger("rasterLines");
    const auto normals = vertexNormals(patch);

    double vmin = std::numeric_limits<double>::infinity();
    double vmax = -std::numeric_limits<double>::infinity();
    for(const auto &p : patchVertices(patch))
    {
        vmin = std::min(vmin, patch.v.dot(p));
        vmax = std::max(vmax, patch.v.dot(p));
    }

    const double range = (vmax - vmin) - 2.0 * EDGE_MARGIN;
    if(range <= 1e-9)
    {
        RCLCPP_WARN(logger, "patch %d is narrower than 2*EDGE_MARGIN -> no lines", patch.id);
        return;
    }

    const int lineCount = 1 + std::max(1, static_cast<int>(std::ceil(range / indexStep - 1e-9)));
    const double spacing = range / (lineCount - 1);
    patch.lineSpacing = spacing;

    for(int i = 0; i < lineCount; ++i)
    {
        const double c = vmin + EDGE_MARGIN + i * spacing;
        RasterLine line;
        for(const auto &poly : slicePatch(patch, normals, c))
        {
            LinePiece piece = buildPiece(resample(poly, SAMPLE_DS), patch.u);
            if(!piece.pos.empty())
                line.pieces.push_back(piece);
        }
        std::sort(line.pieces.begin(), line.pieces.end(),
                  [&](const LinePiece &a, const LinePiece &b)
                  { return a.pos.front().dot(patch.u) < b.pos.front().dot(patch.u); });
        patch.lines.push_back(line);
    }
}

/* ================================================================
   TIMING
   ================================================================ */

// min-jerk ramp: distance covered after time tau*T, as a fraction of V*T (0 .. 0.5)
double rampDistanceFraction(double tau)
{
    return 2.5 * std::pow(tau, 4) - 3.0 * std::pow(tau, 5) + std::pow(tau, 6);
}

double rampTauForFraction(double f)
{
    f = std::clamp(f, 0.0, 0.5);
    double lo = 0.0, hi = 1.0;
    for(int i = 0; i < 50; ++i)
    {
        const double mid = 0.5 * (lo + hi);
        if(rampDistanceFraction(mid) < f)
            lo = mid;
        else
            hi = mid;
    }
    return 0.5 * (lo + hi);
}

void fillVelocities(moveit_msgs::msg::RobotTrajectory &traj)
{
    auto &pts = traj.joint_trajectory.points;
    const std::size_t J = traj.joint_trajectory.joint_names.size();
    for(auto &pt : pts)
    {
        pt.velocities.assign(J, 0.0);
        pt.accelerations.clear();
        pt.effort.clear();
    }
    for(std::size_t k = 1; k + 1 < pts.size(); ++k)
    {
        const double dt = seconds(pts[k + 1]) - seconds(pts[k - 1]);
        if(dt <= 0.0)
            continue;
        for(std::size_t j = 0; j < J; ++j)
            pts[k].velocities[j] = (pts[k + 1].positions[j] - pts[k - 1].positions[j]) / dt;
    }
}

// new timestamps from the probe tip arc length:
// min-jerk ramp (RAMP_TIME) -> constant `speed` -> min-jerk ramp to rest,
// locally slowed down where a joint would exceed JOINT_VEL_SCALE * its limit.
// Returns ok = false (trajectory untouched) if the tip (almost) does not move.
TimingInfo retimeByTipArcLength(moveit_msgs::msg::RobotTrajectory &traj, double speed)
{
    TimingInfo info;
    auto &jt = traj.joint_trajectory;
    auto &pts = jt.points;
    const std::size_t K = pts.size();
    if(K < 2)
        return info;

    info.tips.resize(K);
    std::vector<double> s(K, 0.0);
    for(std::size_t k = 0; k < K; ++k)
    {
        info.tips[k] = tipOf(forwardKinematics(pts[k].positions));
        if(k > 0)
            s[k] = s[k - 1] + (info.tips[k] - info.tips[k - 1]).norm();
    }

    const double L = s.back();
    if(L < 1e-4)
        return info;

    const double T = RAMP_TIME;
    double V = speed;
    if(L < V * T)
        V = L / T;          // too short for full speed: two ramps meet in the middle

    const double rampDist = 0.5 * V * T;
    const double total = 2.0 * T + (L - V * T) / V;

    auto timeAt = [&](double sk)
    {
        if(sk <= rampDist)
            return T * rampTauForFraction(sk / (V * T));
        if(sk >= L - rampDist)
            return total - T * rampTauForFraction((L - sk) / (V * T));
        return T + (sk - rampDist) / V;
    };

    std::vector<double> t(K);
    for(std::size_t k = 0; k < K; ++k)
        t[k] = timeAt(s[k]);

    info.ramp.assign(K - 1, 0);
    info.slowed.assign(K - 1, 0);

    std::vector<double> out(K, 0.0);
    for(std::size_t k = 0; k + 1 < K; ++k)
    {
        double dt = t[k + 1] - t[k];
        const double mid = 0.5 * (t[k] + t[k + 1]);
        info.ramp[k] = (mid < T || mid > total - T) ? 1 : 0;

        double need = 0.0;
        for(std::size_t j = 0; j < jt.joint_names.size(); ++j)
        {
            auto it = jointVelLimit.find(jt.joint_names[j]);
            const double lim = (it != jointVelLimit.end()) ? it->second : JOINT_VEL_SCALE;
            need = std::max(need, std::abs(pts[k + 1].positions[j] - pts[k].positions[j]) / lim);
        }
        if(dt < need)
        {
            dt = need;
            info.slowed[k] = 1;
        }
        dt = std::max(dt, MIN_DT);
        out[k + 1] = out[k] + dt;
    }

    for(std::size_t k = 0; k < K; ++k)
        pts[k].time_from_start = rclcpp::Duration::from_seconds(out[k]);

    fillVelocities(traj);
    info.ok = true;
    return info;
}

/* ================================================================
   PLANNING PRIMITIVES (virtual, the robot does not move)
   ================================================================ */

// Cartesian path from the virtual state; truncated at the first IK flip
double planCartesian(const std::vector<geometry_msgs::msg::Pose> &poses,
                     moveit_msgs::msg::RobotTrajectory &traj,
                     bool &truncated)
{
    gripper_group_interface->setStartState(*virtualState);
    const double fraction =
        gripper_group_interface->computeCartesianPath(poses, SAMPLE_DS, traj, true);

    truncated = false;
    auto &pts = traj.joint_trajectory.points;
    for(std::size_t k = 1; k < pts.size(); ++k)
    {
        double maxStep = 0.0;
        for(std::size_t j = 0; j < pts[k].positions.size(); ++j)
            maxStep = std::max(maxStep, std::abs(pts[k].positions[j] - pts[k - 1].positions[j]));
        if(maxStep > MAX_JOINT_STEP)
        {
            pts.resize(k);
            truncated = true;
            break;
        }
    }
    return fraction;
}

// a Cartesian move that must be achieved completely
bool planCartesianFull(const geometry_msgs::msg::Pose &target, moveit_msgs::msg::RobotTrajectory &traj)
{
    bool truncated = false;
    const double fraction = planCartesian({target}, traj, truncated);
    return fraction >= 0.999 && !truncated && !traj.joint_trajectory.points.empty();
}

bool transferPanAcceptable(const moveit_msgs::msg::RobotTrajectory &traj)
{
    if(!limitShoulderPan)
        return true;
    const auto &jt = traj.joint_trajectory;
    const auto pan = std::find(jt.joint_names.begin(), jt.joint_names.end(), SHOULDER_PAN);
    if(pan == jt.joint_names.end())
        return false;
    const auto index = std::distance(jt.joint_names.begin(), pan);
    double lower = virtualState->getVariablePosition(SHOULDER_PAN);
    double upper = lower;
    for(const auto &point : jt.points)
    {
        lower = std::min(lower, point.positions[index]);
        upper = std::max(upper, point.positions[index]);
    }
    return upper - lower <= transferPanLimit + 1e-6;
}

bool planTransferOMPL(const geometry_msgs::msg::Pose &target,
                      moveit_msgs::msg::RobotTrajectory &traj,
                      int &remainingAttempts)
{
    if(remainingAttempts <= 0)
        return false;

    auto goal = collisionFreeIK(target, *virtualState);
    const double startPan = limitShoulderPan ? virtualState->getVariablePosition(SHOULDER_PAN) : 0.0;
    auto fitsPan = [&]()
    {
        return goal && (!limitShoulderPan ||
                        std::abs(goal->getVariablePosition(SHOULDER_PAN) - startPan) < transferPanLimit);
    };
    if(limitShoulderPan && !fitsPan())
    {
        for(double offset : {-0.5, 0.5})
        {
            if(ikServiceFailed)
                break;
            moveit::core::RobotState hint(*virtualState);
            hint.setVariablePosition(SHOULDER_PAN, startPan + offset);
            hint.enforceBounds(jointGroup);
            goal = collisionFreeIK(target, hint);
            if(goal)
                unwrapJointAngles(*goal, *virtualState);
            if(fitsPan())
                break;
        }
    }
    if(!fitsPan())
        return false;

    moveit_msgs::msg::Constraints constraints;
    if(limitShoulderPan)
    {
        const double goalPan = goal->getVariablePosition(SHOULDER_PAN);
        const double travel = std::abs(goalPan - startPan);

        moveit_msgs::msg::JointConstraint pan;
        pan.joint_name = SHOULDER_PAN;
        pan.position = (startPan + goalPan) / 2.0;
        const double margin = std::min(TRANSFER_PAN_DETOUR, (transferPanLimit - travel) / 2.0);
        pan.tolerance_above = pan.tolerance_below = travel / 2.0 + margin;
        pan.weight = 1.0;
        constraints.joint_constraints.push_back(pan);
    }

    --remainingAttempts;
    gripper_group_interface->setStartState(*virtualState);
    if(!gripper_group_interface->setJointValueTarget(*goal))
        return false;
    MoveGroupInterface::Plan plan;
    gripper_group_interface->setPathConstraints(constraints);
    const auto result = gripper_group_interface->plan(plan);
    gripper_group_interface->clearPathConstraints();
    if(!result || plan.trajectory.joint_trajectory.points.empty() || !transferPanAcceptable(plan.trajectory))
        return false;
    traj = std::move(plan.trajectory);
    return true;
}

// adds the segment to `out` and advances the virtual state (tentatively)
void stageSegment(Segment &seg, std::vector<Segment> &out)
{
    auto &pts = seg.trajectory.joint_trajectory.points;
    if(pts.size() < 2)
        return;                     // no motion
    setVirtualState(pts.back().positions);
    out.push_back(seg);
}

// Retract along the probe axis before trying a transfer.
bool planLift(std::vector<Segment> &out)
{
    const Eigen::Isometry3d T = virtualTool0();
    const Eigen::Vector3d normal = -T.linear().col(2);
    for(double distance : {JUMP_LIFT, JUMP_LIFT / 2.0, JUMP_LIFT / 4.0})
    {
        Segment seg;
        seg.targetPose = shiftedPose(toPoseMsg(T), normal * distance);
        seg.type = "LIFT";
        seg.note = "lift";
        if(planCartesianFull(seg.targetPose, seg.trajectory))
        {
            retimeByTipArcLength(seg.trajectory, JUMP_SPEED);
            stageSegment(seg, out);
            return true;
        }
    }
    return false;
}

// Transfer above the next line, then descend along the probe axis.
bool planApproach(const geometry_msgs::msg::Pose &target,
                  const Eigen::Vector3d &targetNormal,
                  std::vector<Segment> &out, int &remainingAttempts)
{
    const moveit::core::RobotState start(*virtualState);
    for(double clearance : {JUMP_LIFT, JUMP_LIFT / 2.0, JUMP_LIFT / 4.0})
    {
        Segment transfer;
        transfer.targetPose = shiftedPose(target, targetNormal * clearance);
        transfer.type = "LIFT";
        if(planCartesianFull(transfer.targetPose, transfer.trajectory) &&
           transferPanAcceptable(transfer.trajectory))
        {
            retimeByTipArcLength(transfer.trajectory, JUMP_SPEED);
            transfer.note = "transfer";
        }
        else if(planTransferOMPL(transfer.targetPose, transfer.trajectory, remainingAttempts))
        {
            transfer.note = "transfer_ompl";
        }
        else
        {
            continue;
        }
        stageSegment(transfer, out);

        Segment lower;
        lower.targetPose = target;
        lower.type = "LIFT";
        lower.note = "lower";
        if(planCartesianFull(target, lower.trajectory))
        {
            retimeByTipArcLength(lower.trajectory, JUMP_SPEED);
            stageSegment(lower, out);
            return true;
        }

        *virtualState = start;
        out.clear();
    }
    return false;
}

// appends the segment to the patch plan; the virtual state was already advanced
void commitSegment(PatchPlan &plan, const Segment &seg, int lineId, bool addLogRow)
{
    const auto &pts = seg.trajectory.joint_trajectory.points;
    const double duration = seconds(pts.back()) - seconds(pts.front());

    if(addLogRow)
    {
        plan.log.push_back({plan.patchId, lineId, seg.type, plan.clock, plan.clock + duration,
                            tipOf(forwardKinematics(pts.front().positions)), seg.note});
    }
    plan.clock += duration;

    Waypoint wp;
    wp.pose = seg.targetPose;
    wp.typeOfWaypoint = waypointType::TRIANGLE;   // only used by the diagnostic execution branch
    wp.triangle = nullptr;
    wp.trajectory = seg.trajectory;
    plan.waypoints.push_back(wp);
}

// one log row per run of equal type along the scan line
void commitScanLine(PatchPlan &plan, const Segment &line, const TimingInfo &timing,
                    const std::vector<int> &sampleOf, const std::vector<Zone> &zone, int lineId)
{
    const auto &pts = line.trajectory.joint_trajectory.points;
    std::string runType;
    double runStart = 0.0;
    Eigen::Vector3d runPos = Eigen::Vector3d::Zero();

    for(std::size_t k = 0; k + 1 < pts.size(); ++k)
    {
        const std::string type =
            timing.ramp[k]   ? "RAMP" :
            timing.slowed[k] ? "SLOWDOWN" :
                               zoneName(zone[sampleOf[k]]);
        const double tk = seconds(pts[k]);
        if(type != runType)
        {
            if(!runType.empty())
                plan.log.push_back({plan.patchId, lineId, runType,
                                    plan.clock + runStart, plan.clock + tk, runPos, ""});
            runType = type;
            runStart = tk;
            runPos = timing.tips[k];
        }
    }
    if(!runType.empty())
        plan.log.push_back({plan.patchId, lineId, runType,
                            plan.clock + runStart, plan.clock + seconds(pts.back()), runPos, ""});

    commitSegment(plan, line, lineId, false);
}

/* ================================================================
   SCANNING A LINE PIECE
   ================================================================ */

bool collisionFreeState(moveit::core::RobotState &state)
{
    if(!state.satisfiesBounds(jointGroup))
        return false;
    auto request = std::make_shared<GetStateValidity::Request>();
    request->group_name = jointGroup->getName();
    moveit::core::robotStateToRobotStateMsg(state, request->robot_state);

    const auto client = stateValidityClient.lock();
    auto pending = client->async_send_request(request);
    if(pending.wait_for(std::chrono::seconds(2)) != std::future_status::ready)
    {
        client->remove_pending_request(pending);
        RCLCPP_ERROR(node->get_logger(), "MoveIt check_state_validity service stopped responding");
        ikServiceFailed = true;
        return false;
    }
    return pending.get()->valid;
}

bool followsScanPose(const Eigen::Isometry3d &actual, const Eigen::Vector3d &targetPosition,
                     const Eigen::Quaterniond &targetRotation)
{
    const Eigen::Vector3d axis = targetRotation * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d targetTip = targetPosition + probeLength * axis;
    if((tipOf(actual) - targetTip).norm() > BRIDGE_POSITION_TOLERANCE)
        return false;
    if(freeYaw)
        return actual.linear().col(2).dot(axis) >= std::cos(BRIDGE_ORIENTATION_TOLERANCE);
    return targetRotation.angularDistance(Eigen::Quaterniond(actual.linear())) <=
           BRIDGE_ORIENTATION_TOLERANCE;
}

// Interpolate missing samples or a larger joint step only when the resulting
// motion still follows the raster and every intermediate state is valid.
bool bridgeScanSamples(const std::vector<geometry_msgs::msg::Pose> &poses,
                       int first, int last, const std::vector<double> &from,
                       const std::vector<double> &to, moveit::core::RobotState check)
{
    double maxTravel = 0.0;
    for(std::size_t j = 0; j < from.size(); ++j)
        maxTravel = std::max(maxTravel, std::abs(to[j] - from[j]));
    const int intervals = last - first;
    const int subdivisions = std::max(2, static_cast<int>(
        std::ceil(maxTravel / (intervals * BRIDGE_COLLISION_STEP))));

    std::vector<double> positions(from.size());
    for(int sample = first; sample < last; ++sample)
    {
        const auto &a = poses[sample];
        const auto &b = poses[sample + 1];
        const Eigen::Vector3d aPosition(a.position.x, a.position.y, a.position.z);
        const Eigen::Vector3d bPosition(b.position.x, b.position.y, b.position.z);
        const Eigen::Quaterniond aRotation(a.orientation.w, a.orientation.x, a.orientation.y, a.orientation.z);
        const Eigen::Quaterniond bRotation(b.orientation.w, b.orientation.x, b.orientation.y, b.orientation.z);

        for(int sub = 1; sub <= subdivisions; ++sub)
        {
            if(!rclcpp::ok() || ikServiceFailed)
                return false;
            if(sample + 1 == last && sub == subdivisions)
                break;  // the IK service checked the final state

            const double local = static_cast<double>(sub) / subdivisions;
            const double fraction = (sample - first + local) / intervals;
            for(std::size_t j = 0; j < positions.size(); ++j)
                positions[j] = from[j] + fraction * (to[j] - from[j]);
            check.setJointGroupPositions(jointGroup, positions);
            check.update();

            const Eigen::Isometry3d actual = check.getGlobalLinkTransform("base_link").inverse() *
                                             check.getGlobalLinkTransform("tool0");
            const Eigen::Quaterniond targetRotation = aRotation.slerp(local, bRotation);
            if(!followsScanPose(actual, aPosition + local * (bPosition - aPosition), targetRotation) ||
               !collisionFreeState(check))
                return false;
        }
    }
    return true;
}

bool extendUnbrokenLine(const std::vector<geometry_msgs::msg::Pose> &poses,
                        std::vector<trajectory_msgs::msg::JointTrajectoryPoint> &points,
                        std::vector<int> &sampleOf, moveit::core::RobotState &seed)
{
    const int first = sampleOf.back();
    const int limit = std::min(static_cast<int>(poses.size()) - 1, first + MAX_IK_GAP_SAMPLES + 1);
    const auto from = points.back().positions;
    const Eigen::Isometry3d reference = forwardKinematics(from);
    for(int last = first + 1; last <= limit && rclcpp::ok() && !ikServiceFailed; ++last)
    {
        // Retry the next sample with a different seed before looking farther down the line.
        const int seedCount = last == first + 1 ? (freeYaw ? 4 : 3) : 1;
        for(int attempt = 0; attempt < seedCount && !ikServiceFailed; ++attempt)
        {
            moveit::core::RobotState hint(seed);
            if(!freeYaw && attempt > 0 && jointGroup->hasJointModel("wrist_2_joint"))
            {
                const double offset = attempt == 1 ? 0.35 : -0.35;
                hint.setVariablePosition("wrist_2_joint", hint.getVariablePosition("wrist_2_joint") + offset);
                hint.enforceBounds(jointGroup);
            }
            const auto pose = freeYaw ? axialYawPose(poses[last], reference, AXIAL_YAW_OPTIONS[attempt]) : poses[last];
            auto solution = collisionFreeIK(pose, hint);
            if(!solution)
                continue;
            unwrapJointAngles(*solution, seed);
            std::vector<double> to;
            solution->copyJointGroupPositions(jointGroup, to);
            bool checked = false;
            if(freeYaw && jointGroup->hasJointModel(WRIST_3) &&
               std::abs(solution->getVariablePosition(WRIST_3) - seed.getVariablePosition(WRIST_3)) > 1e-6)
            {
                auto held = *solution;
                held.setVariablePosition(WRIST_3, seed.getVariablePosition(WRIST_3));
                held.update();
                std::vector<double> heldPositions;
                held.copyJointGroupPositions(jointGroup, heldPositions);
                const auto &p = pose.position;
                const auto &q = pose.orientation;
                if(followsScanPose(forwardKinematics(heldPositions), Eigen::Vector3d(p.x, p.y, p.z),
                                   Eigen::Quaterniond(q.w, q.x, q.y, q.z)) &&
                   collisionFreeState(held) && bridgeScanSamples(poses, first, last, from, heldPositions, seed))
                {
                    solution = std::move(held);
                    to = std::move(heldPositions);
                    checked = true;
                }
            }
            if(!checked && !bridgeScanSamples(poses, first, last, from, to, seed))
                continue;

            for(int sample = first + 1; sample <= last; ++sample)
            {
                const double fraction = static_cast<double>(sample - first) / (last - first);
                auto &point = points.emplace_back();
                point.positions.resize(to.size());
                for(std::size_t j = 0; j < to.size(); ++j)
                    point.positions[j] = from[j] + fraction * (to[j] - from[j]);
                sampleOf.push_back(sample);
            }
            if(last > first + 1)
                RCLCPP_INFO(node->get_logger(), "No-break raster bridged %d missing samples", last - first - 1);
            seed = *solution;
            return true;
        }
    }
    return false;
}

void scanPiece(PatchPlan &plan, const Patch &patch, int lineId, const LinePiece &piece, int direction)
{
    auto logger = rclcpp::get_logger("rasterScan");

    std::vector<Eigen::Vector3d> pos = piece.pos;
    std::vector<Eigen::Vector3d> nrm = piece.nrm;
    std::vector<Zone> zone = piece.zone;
    if(direction < 0)
    {
        std::reverse(pos.begin(), pos.end());
        std::reverse(nrm.begin(), nrm.end());
        std::reverse(zone.begin(), zone.end());
    }

    const Eigen::Vector3d xDir = (ROTATE_YAW_ON_REVERSE && direction < 0) ? Eigen::Vector3d(-patch.u) : patch.u;

    const int M = static_cast<int>(pos.size());
    std::vector<geometry_msgs::msg::Pose> poses(M);
    for(int i = 0; i < M; ++i)
        poses[i] = toolPoseFor(pos[i], nrm[i], xDir);

    int firstRoi = M;
    int lastRoi = -1;
    for(int i = 0; i < M; ++i)
    {
        if(zone[i] == Zone::ROI)
        {
            firstRoi = std::min(firstRoi, i);
            lastRoi = i;
        }
    }

    std::vector<char> covered(M, 0);
    const int skip = std::max(1, static_cast<int>(std::lround(RESTART_SKIP / SAMPLE_DS)));

    int i = 0;
    auto nextStart = [&]()
    {
        if(noBreak)
            i = i < firstRoi ? firstRoi : M;
        else
            i += skip;
    };
    int remainingAttempts = MAX_TRANSFER_PLANS_PER_PIECE;
    while(rclcpp::ok() && !ikServiceFailed && i < M - 1 && i <= lastRoi)
    {
        const moveit::core::RobotState savedState(*virtualState);
        const Eigen::Isometry3d reference = virtualTool0();
        std::vector<Segment> approach;
        bool approached = false;
        for(double yaw : AXIAL_YAW_OPTIONS)
        {
            if(ikServiceFailed || !rclcpp::ok())
                break;
            const auto target = freeYaw ? axialYawPose(poses[i], reference, yaw) : poses[i];
            if(collisionFreeIK(target, savedState) && planApproach(target, nrm[i], approach, remainingAttempts))
            {
                approached = true;
                break;
            }
            *virtualState = savedState;
            approach.clear();
            if(!freeYaw)
                break;
        }
        if(!approached)
        {
            nextStart();
            continue;
        }

        Segment line;
        line.type = "SCAN";
        auto &jt = line.trajectory.joint_trajectory;
        jt.joint_names = jointGroup->getVariableNames();

        // Solve at each mesh sample. Feeding a sparse retimed trajectory back
        // into the scan would lose the surface waypoints on curved workpieces.
        moveit::core::RobotState seed(*virtualState);
        jt.points.emplace_back();
        seed.copyJointGroupPositions(jointGroup, jt.points.back().positions);
        std::vector<int> sampleOf{i};
        while(sampleOf.back() + 1 < M && rclcpp::ok() && !ikServiceFailed)
        {
            if(noBreak)
            {
                if(!extendUnbrokenLine(poses, jt.points, sampleOf, seed))
                    break;
                continue;
            }

            const int sample = sampleOf.back() + 1;
            const auto solution = collisionFreeIK(poses[sample], seed);
            if(!solution)
                break;
            trajectory_msgs::msg::JointTrajectoryPoint point;
            solution->copyJointGroupPositions(jointGroup, point.positions);
            const auto &previous = jt.points.back().positions;
            if(!std::equal(previous.begin(), previous.end(), point.positions.begin(),
                           [](double a, double b) { return std::abs(a - b) <= MAX_JOINT_STEP; }))
                break;
            jt.points.push_back(std::move(point));
            sampleOf.push_back(sample);
            seed = *solution;
        }
        if(noBreak && sampleOf.back() < lastRoi)
        {
            *virtualState = savedState;
            nextStart();
            continue;
        }

        // A line is usable only if the probe can retract from its endpoint.
        // Back up a few millimetres if the end lies against a reach limit.
        std::vector<Segment> retraction;
        int reached = sampleOf.back();
        for(int tries = 0; tries < 3 && !ikServiceFailed; ++tries)
        {
            if(reached - i < MIN_PROGRESS_SAMPLES ||
               std::count(zone.begin() + i, zone.begin() + reached + 1, Zone::ROI) < 2)
                break;

            setVirtualState(jt.points.back().positions);
            if(planLift(retraction) && !retraction.empty())
                break;
            if(tries == 2 || reached - i <= skip)
                break;
            const int earlier = noBreak ? std::max(lastRoi, reached - skip) : reached - skip;
            if(earlier == reached)
                break;
            reached = earlier;
            sampleOf.resize(reached - i + 1);
            jt.points.resize(sampleOf.size());
        }
        if(retraction.empty())
        {
            *virtualState = savedState;
            nextStart();
            continue;
        }

        const TimingInfo timing = retimeByTipArcLength(line.trajectory, scanSpeed);
        if(!timing.ok)
        {
            *virtualState = savedState;
            nextStart();
            continue;
        }
        if(noBreak)
        {
            // Use position-only interpolation for the exact joint segments
            // checked by bridgeScanSamples. Cubic splines could overshoot them.
            for(auto &point : jt.points)
                point.velocities.clear();
        }
        line.targetPose = freeYaw ? toPoseMsg(forwardKinematics(jt.points.back().positions)) : poses[reached];

        // commit approach + scan line
        for(const auto &seg : approach)
            commitSegment(plan, seg, lineId, true);
        commitScanLine(plan, line, timing, sampleOf, zone, lineId);
        for(const auto &seg : retraction)
            commitSegment(plan, seg, lineId, true);

        for(int m = i; m <= reached; ++m)
            covered[m] = 1;

        if(reached >= lastRoi)
            break;                  // only the edge margin remains

        RCLCPP_WARN(logger, "patch %d line %d: unreachable after sample %d/%d, restarting further on",
                    patch.id, lineId, reached, M);
        i = reached + skip;
    }

    if(noBreak && lastRoi >= 0 && !covered[firstRoi])
        RCLCPP_WARN(logger, "patch %d line %d: no continuous scan and retraction for this piece",
                    patch.id, lineId);

    // log uncovered parts of the scan region and count the covered area
    double coveredLength = 0.0;
    int run = -1;
    for(int m = 0; m <= M; ++m)
    {
        const bool uncoveredRoi = (m < M) && zone[m] == Zone::ROI && !covered[m];
        if(m > 0 && m < M && covered[m] && covered[m - 1] &&
           zone[m] == Zone::ROI && zone[m - 1] == Zone::ROI)
            coveredLength += ((pos[m] - standoff * nrm[m]) -
                              (pos[m - 1] - standoff * nrm[m - 1])).norm();

        if(uncoveredRoi && run < 0)
        {
            run = m;
        }
        else if(!uncoveredRoi && run >= 0)
        {
            const double lengthMm = (m - run) * SAMPLE_DS * 1000.0;
            plan.log.push_back({plan.patchId, lineId, "UNCOVERED", plan.clock, plan.clock, pos[run],
                                "length_mm=" + std::to_string(lengthMm) +
                                    (noBreak ? " reason=no_break_piece_unavailable" : "")});
            run = -1;
        }
    }
    const bool outerLine = lineId == 0 || lineId + 1 == static_cast<int>(patch.lines.size());
    plan.coveredArea += coveredLength * patch.lineSpacing * (outerLine ? 0.5 : 1.0);
}

/* ================================================================
   PATCH ORDER + PATCH PLANNING
   ================================================================ */

struct StartChoice
{
    int patchIndex = -1;
    bool fromLastLine = false;
    int direction = 1;
    double distance = std::numeric_limits<double>::infinity();
};

int firstNonEmptyLine(const Patch &patch, bool fromLast)
{
    const int n = static_cast<int>(patch.lines.size());
    for(int k = 0; k < n; ++k)
    {
        const int idx = fromLast ? n - 1 - k : k;
        if(!patch.lines[idx].pieces.empty())
            return idx;
    }
    return -1;
}

// patch + raster corner whose first sample is closest to the current probe tip
StartChoice chooseNextPatch(const std::vector<Patch> &patches, const std::vector<int> &todo,
                           bool startingFromBase)
{
    const int first = startingFromBase ? *std::min_element(todo.begin(), todo.end(), [&](int a, int b)
        { return patches[a].baseDistance < patches[b].baseDistance; }) : -1;
    const Eigen::Vector3d tip = tipOf(virtualTool0());
    StartChoice best;

    for(int idx : todo)
    {
        if(startingFromBase && idx != first)
            continue;
        const Patch &patch = patches[idx];
        for(bool fromLast : {false, true})
        {
            const int lineIdx = firstNonEmptyLine(patch, fromLast);
            if(lineIdx < 0)
                continue;
            const RasterLine &line = patch.lines[lineIdx];
            for(int dir : {1, -1})
            {
                const Eigen::Vector3d start =
                    (dir > 0) ? line.pieces.front().pos.front() : line.pieces.back().pos.back();
                const double d = (start - tip).norm();
                if(d < best.distance)
                {
                    best.patchIndex = idx;
                    best.fromLastLine = fromLast;
                    best.direction = dir;
                    best.distance = d;
                }
            }
        }
    }
    return best;
}

PatchPlan planPatch(const Patch &patch, bool fromLastLine, int startDirection)
{
    auto logger = rclcpp::get_logger("rasterScan");
    PatchPlan plan;
    plan.patchId = patch.id;

    const int n = static_cast<int>(patch.lines.size());
    int direction = startDirection;

    for(int k = 0; k < n && rclcpp::ok() && !ikServiceFailed; ++k)
    {
        const int lineId = fromLastLine ? n - 1 - k : k;
        const RasterLine &line = patch.lines[lineId];
        if(line.pieces.empty())
            continue;

        if(direction > 0)
        {
            for(const auto &piece : line.pieces)
                scanPiece(plan, patch, lineId, piece, +1);
        }
        else
        {
            for(auto it = line.pieces.rbegin(); it != line.pieces.rend(); ++it)
                scanPiece(plan, patch, lineId, *it, -1);
        }
        direction = -direction;     // zig-zag

        RCLCPP_WARN(logger, "patch %d: line %d/%d planned, plan duration %.1f s",
                    patch.id, k + 1, n, plan.clock);
    }

    return plan;
}

void writeSegmentLog(const PatchPlan &plan)
{
    auto logger = rclcpp::get_logger("rasterScan");
    const std::string name = "scan_segments_patch" + std::to_string(plan.patchId) + ".csv";
    std::ofstream file(name);
    if(!file.is_open())
    {
        RCLCPP_ERROR(logger, "Could not open %s", name.c_str());
        return;
    }
    file.precision(9);
    file << "patch_id,line_id,type,t_start,t_end,x,y,z,note\n";
    for(const auto &e : plan.log)
    {
        file << e.patchId << "," << e.lineId << "," << e.type << ","
             << e.tStart << "," << e.tEnd << ","
             << e.p.x() << "," << e.p.y() << "," << e.p.z() << ","
             << e.note << "\n";
    }
    RCLCPP_WARN(logger, "Wrote %zu rows to %s", plan.log.size(), name.c_str());
}

}   // namespace

/* ================================================================
   ENTRY POINT
   ================================================================ */

bool runRasterScan(std::atomic<bool> &measuring,
                   std::vector<geometry_msgs::msg::Point> &tracePoints,
                   double &totalPathLength,
                   std::chrono::steady_clock::time_point &tracingStart,
                   std::chrono::steady_clock::time_point &tracingEnd,
                   bool &executionAttempted,
                   const Eigen::Isometry3d &meshPose, bool noBreakRequested)
{
    auto logger = rclcpp::get_logger("rasterScan");

    workpieceInBase = meshPose;
    indexStep = node->get_parameter_or("raster_index_step", DEFAULT_INDEX_STEP);
    scanSpeed = node->get_parameter_or("raster_scan_speed", DEFAULT_SCAN_SPEED);
    standoff = node->get_parameter_or("raster_standoff", RASTER_DEFAULT_STANDOFF);
    probeLength = node->get_parameter_or("raster_probe_length", PEN_LENGTH);
    flipNormals = node->get_parameter_or("raster_flip_normals", false);
    noBreak = noBreakRequested;
    freeYaw = noBreak && node->get_parameter_or("raster_free_yaw", false);
    transferPanLimit = node->get_parameter_or("raster_transfer_pan_limit", DEFAULT_TRANSFER_PAN_LIMIT);
    if(!std::isfinite(transferPanLimit) || transferPanLimit <= 0.0)
    {
        RCLCPP_ERROR(logger, "raster_transfer_pan_limit must be positive (radians)");
        return false;
    }
    const bool planOnly = node->get_parameter_or("raster_plan_only", false);
    if(!std::isfinite(indexStep) || indexStep < SAMPLE_DS ||
       !std::isfinite(scanSpeed) || scanSpeed <= 0.0 ||
       !std::isfinite(standoff) || standoff <= 0.0 ||
       !std::isfinite(probeLength) || probeLength < 0.0)
    {
        RCLCPP_ERROR(logger, "Raster requires index step >= 0.001 m, positive speed and standoff, and nonnegative probe length");
        return false;
    }

    gripper_group_interface->setPoseReferenceFrame("base_link");
    if(!gripper_group_interface->setEndEffectorLink("tool0"))
    {
        RCLCPP_ERROR(logger, "Could not set tool0 as the raster planning link");
        return false;
    }
    gripper_group_interface->setMaxVelocityScalingFactor(JOINT_VEL_SCALE);
    ikServiceFailed = false;
    const auto client = node->create_client<GetPositionIK>("compute_ik");
    ikClient = client;
    if(!client->wait_for_service(std::chrono::seconds(5)))
    {
        RCLCPP_ERROR(logger, "MoveIt compute_ik service unavailable");
        return false;
    }

    rclcpp::Client<GetStateValidity>::SharedPtr validityClient;
    if(noBreak)
    {
        validityClient = node->create_client<GetStateValidity>("check_state_validity");
        stateValidityClient = validityClient;
        if(!validityClient->wait_for_service(std::chrono::seconds(5)))
        {
            RCLCPP_ERROR(logger, "No-break raster requires MoveIt check_state_validity");
            return false;
        }
    }

    auto current = gripper_group_interface->getCurrentState(5.0);
    if(!current)
    {
        RCLCPP_ERROR(logger, "Could not get the current robot state");
        return false;
    }
    // Keep the MoveIt model alive only for this run, before ROS teardown.
    moveit::core::RobotState planningState(*current);
    virtualState = &planningState;
    jointGroup = virtualState->getJointModelGroup(gripper_group_interface->getName());
    if(jointGroup == nullptr)
    {
        RCLCPP_ERROR(logger, "Joint model group %s not found", gripper_group_interface->getName().c_str());
        return false;
    }

    const auto &variables = jointGroup->getVariableNames();
    const bool applyPanLimit = node->get_parameter_or("raster_limit_pan", true);
    limitShoulderPan = applyPanLimit &&
        std::find(variables.begin(), variables.end(), SHOULDER_PAN) != variables.end();
    RCLCPP_INFO(logger, "Raster no-break %s, probe-axis yaw %s",
                noBreak ? "enabled" : "disabled", freeYaw ? "free" : "fixed");
    if(limitShoulderPan)
        RCLCPP_INFO(logger, "Transfer shoulder-pan limit %.1f deg", transferPanLimit * 180.0 / M_PI);
    else
        RCLCPP_WARN(logger, "Extra transfer shoulder-pan limit disabled");
    jointVelLimit.clear();
    const auto model = gripper_group_interface->getRobotModel();
    for(const auto &name : jointGroup->getVariableNames())
    {
        const auto &bounds = model->getVariableBounds(name);
        const double vmax = bounds.velocity_bounded_ ? bounds.max_velocity_ : 1.0;
        jointVelLimit[name] = JOINT_VEL_SCALE * vmax;
    }

    RCLCPP_INFO(logger, "Raster spacing %.1f mm, tip speed %.1f mm/s, tip standoff %.1f mm",
                indexStep * 1000.0, scanSpeed * 1000.0, standoff * 1000.0);

    /* ---------------- patches + lines ---------------- */

    std::vector<Patch> patches = findPatches();
    RCLCPP_WARN(logger, "%zu patches found in %u triangles", patches.size(), mesh->triangle_count);

    std::vector<int> todo;
    double totalArea = 0.0;
    for(auto &patch : patches)
    {
        if(patch.area < MIN_PATCH_AREA)
        {
            RCLCPP_WARN(logger, "patch %d skipped: area %.5f m^2 < MIN_PATCH_AREA", patch.id, patch.area);
            continue;
        }
        if(patch.normal.z() < DOWNWARD_NORMAL_Z)
        {
            RCLCPP_WARN(logger, "patch %d skipped: points downwards (bottom)", patch.id);
            continue;
        }

        choosePatchAxes(patch);
        buildPatchLines(patch);

        std::size_t pieces = 0;
        for(const auto &line : patch.lines)
            pieces += line.pieces.size();
        if(pieces == 0)
        {
            RCLCPP_WARN(logger, "patch %d skipped: no raster lines", patch.id);
            continue;
        }

        RCLCPP_WARN(logger,
            "patch %d: %zu triangles, area %.3f m^2, normal (%.2f %.2f %.2f), "
            "scan dir (%.2f %.2f %.2f), %zu lines, spacing %.1f mm",
            patch.id, patch.triangles.size(), patch.area,
            patch.normal.x(), patch.normal.y(), patch.normal.z(),
            patch.u.x(), patch.u.y(), patch.u.z(),
            patch.lines.size(), patch.lineSpacing * 1000.0);

        for(int triangle : patch.triangles)
            patch.baseDistance = std::min(patch.baseDistance, triangleBaseDistance(triangle));
        todo.push_back(patch.id);
        totalArea += patch.area;
    }

    if(todo.empty())
    {
        RCLCPP_ERROR(logger, "No patch to scan");
        return false;
    }

    /* ---------------- planning ---------------- */

    const auto planningStart = std::chrono::steady_clock::now();
    std::vector<PatchPlan> plans;
    PatchPlan entryPlan;
    if(node->get_parameter_or("raster_use_scan_start", false))
    {
        std::vector<double> startJoints;
        virtualState->copyJointGroupPositions(jointGroup, startJoints);
        if(!std::equal(startJoints.begin(), startJoints.end(),
                       SCAN_READY_JOINTS.begin(), SCAN_READY_JOINTS.end(),
                       [](double a, double b) { return std::abs(a - b) <= 0.001; }))
        {
            MoveGroupInterface::Plan entry;
            gripper_group_interface->setStartState(*virtualState);
            gripper_group_interface->setPlanningTime(SCAN_START_PLANNING_TIME);
            if(gripper_group_interface->setJointValueTarget(SCAN_READY_JOINTS) &&
               gripper_group_interface->plan(entry) &&
               entry.trajectory.joint_trajectory.points.size() > 1)
            {
                Segment segment;
                segment.trajectory = std::move(entry.trajectory);
                segment.type = "LIFT";
                segment.note = "scan_start";
                setVirtualState(segment.trajectory.joint_trajectory.points.back().positions);
                segment.targetPose = toPoseMsg(virtualTool0());
                commitSegment(entryPlan, segment, -1, true);
            }
            else
            {
                RCLCPP_WARN(logger, "Could not plan to the scan-ready pose. Planning from current joints.");
            }
        }
    }
    gripper_group_interface->setPlanningTime(TRANSFER_PLANNING_TIME);

    bool startingFromBase = true;
    while(!todo.empty() && rclcpp::ok() && !ikServiceFailed)
    {
        const StartChoice choice = chooseNextPatch(patches, todo, startingFromBase);
        if(choice.patchIndex < 0)
            break;

        if(startingFromBase)
            RCLCPP_INFO(logger, "Closest remaining patch to robot base: %d (%.0f mm)",
                        choice.patchIndex, 1000.0 * patches[choice.patchIndex].baseDistance);
        RCLCPP_WARN(logger, "planning patch %d (start %.0f mm away, %s line, direction %+d)",
                    choice.patchIndex, choice.distance * 1000.0,
                    choice.fromLastLine ? "last" : "first", choice.direction);

        PatchPlan plan = planPatch(patches[choice.patchIndex], choice.fromLastLine, choice.direction);
        if(!plan.waypoints.empty() && !entryPlan.waypoints.empty())
        {
            for(auto &row : plan.log)
            {
                row.tStart += entryPlan.clock;
                row.tEnd += entryPlan.clock;
            }
            entryPlan.log.front().patchId = plan.patchId;
            plan.log.insert(plan.log.begin(), entryPlan.log.front());
            plan.waypoints.insert(plan.waypoints.begin(), std::move(entryPlan.waypoints.front()));
            plan.clock += entryPlan.clock;
            entryPlan.waypoints.clear();
        }
        writeSegmentLog(plan);

        const Patch &patch = patches[choice.patchIndex];
        RCLCPP_WARN(logger, "patch %d planned: %zu segments, %.1f s, covered %.1f%% of patch area",
                    patch.id, plan.waypoints.size(), plan.clock,
                    100.0 * plan.coveredArea / patch.area);

        startingFromBase = startingFromBase && plan.waypoints.empty();
        plans.push_back(std::move(plan));
        todo.erase(std::remove(todo.begin(), todo.end(), choice.patchIndex), todo.end());
    }

    double coveredArea = 0.0;
    double totalDuration = 0.0;
    for(const auto &plan : plans)
    {
        coveredArea += plan.coveredArea;
        totalDuration += plan.clock;
    }
    if(!rclcpp::ok() || ikServiceFailed)
        return false;
    if(coveredArea <= 0.0)
    {
        RCLCPP_ERROR(logger, "No raster scan region could be planned");
        return false;
    }
    const float coveragePercent = static_cast<float>(std::min(100.0, 100.0 * coveredArea / totalArea));

    RCLCPP_WARN(logger,
        "RASTER PLANNING FINISHED: %zu patches, scan area coverage %.1f%% "
        "(edge margins never count as covered), total duration %.1f min, planning took %.1f s",
        plans.size(), coveragePercent, totalDuration / 60.0,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - planningStart).count());

    gripper_group_interface->setStartStateToCurrentState();

    if(planOnly)
        return true;

    /* ---------------- execution, patch by patch ---------------- */

    if(!confirmPathExecution(coveragePercent, "eligible raster area"))
    {
        RCLCPP_WARN(logger, "raster execution cancelled by user");
        return false;
    }

    executionAttempted = true;
    tracePoints.clear();
    totalPathLength = 0.0;
    tracingStart = std::chrono::steady_clock::now();
    measuring.store(true);

    bool allOk = true;
    for(const auto &plan : plans)
    {
        if(plan.waypoints.empty())
        {
            RCLCPP_WARN(logger, "patch %d has nothing to execute", plan.patchId);
            continue;
        }

        RCLCPP_WARN(logger, "executing patch %d (%.1f s)", plan.patchId, plan.clock);
        const std::string csv = "final_trajectory_patch" + std::to_string(plan.patchId) + ".csv";
        if(!executePlannedPath(plan.waypoints, csv, true))
        {
            // the robot is no longer where the next patch plan starts -> stop
            RCLCPP_ERROR(logger, "patch %d execution FAILED, remaining patches are not executed",
                         plan.patchId);
            allOk = false;
            break;
        }
    }

    measuring.store(false);
    tracingEnd = std::chrono::steady_clock::now();
    return allOk;
}
