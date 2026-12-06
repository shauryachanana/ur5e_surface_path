#include "rasterPlanning.hpp"

#include <moveit/robot_state/robot_state.hpp>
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

// true  = coarse/fast settings for Gazebo development (~1 min per face)
// false = real scan settings
constexpr bool RASTER_TEST_MODE = true;

// maximum distance between two neighbouring raster lines
// (depends on the probe footprint -> update when the probe is known)
constexpr double INDEX_STEP = RASTER_TEST_MODE ? 0.050 : 0.005;
// constant probe tip speed while scanning
constexpr double SCAN_SPEED = RASTER_TEST_MODE ? 0.050 : 0.010;

// distance between two points along a raster line
constexpr double SAMPLE_DS = 0.001;
// lines start/end this far inside the patch border (ECT edge effect zone)
constexpr double EDGE_MARGIN = 0.005;
// a line is extended this far before/after its scan region (ROI);
// the part beyond the patch border continues in the surface plane (air)
constexpr double RUN_IN = 0.010;
// duration of a min-jerk speed ramp (0 -> SCAN_SPEED and back)
constexpr double RAMP_TIME = 0.5;
// probe tip speed for lift / transfer / lower moves
constexpr double JUMP_SPEED = 0.030;

// neighbouring triangles belong to the same patch if their normals differ less than this
constexpr double PATCH_ANGLE_DEG = 30.0;
// ...and if the triangle normal differs less than this from the patch mean normal
constexpr double PATCH_MAX_DEV_DEG = 30.0;
// smaller patches are skipped (mesh slivers, flipped triangles)
constexpr double MIN_PATCH_AREA = 2.0 * INDEX_STEP * INDEX_STEP;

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
// timeout of the cheap IK pre-check before expensive planning
// (too short -> reachable starts are skipped falsely; too long -> slow on unreachable faces)
constexpr double IK_TIMEOUT = 0.05;

// mesh [mm] -> base_link [m]. MUST match cube_joint in urdf/ur5e_cube.urdf.xacro
// and the transform used in the rest of the project: (-x, -y + 0.65, z)
constexpr double MESH_SCALE = 0.001;
constexpr double MESH_OFFSET_Y = 0.65;

namespace
{

/* ================================================================
   DATA
   ================================================================ */

enum class Zone { AIR, EDGE, ROI };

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
std::shared_ptr<moveit::core::RobotState> virtualState;
const moveit::core::JointModelGroup *jointGroup = nullptr;
std::unordered_map<std::string, double> jointVelLimit;
// true after a scan line: the next motion must start with a lift
bool robotOnSurface = false;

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
    return Eigen::Vector3d(
        -mesh->vertices[index * 3 + 0] * MESH_SCALE,
        -mesh->vertices[index * 3 + 1] * MESH_SCALE + MESH_OFFSET_Y,
         mesh->vertices[index * 3 + 2] * MESH_SCALE);
}

// same sign convention as orientationFor() in pathPlanning.cpp
Eigen::Vector3d meshTriangleNormal(int t)
{
    Eigen::Vector3d n(
        -mesh->triangle_normals[t * 3 + 0],
        -mesh->triangle_normals[t * 3 + 1],
         mesh->triangle_normals[t * 3 + 2]);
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

const char *zoneName(Zone z)
{
    switch(z)
    {
        case Zone::AIR:  return "AIR";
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
    return st.getGlobalLinkTransform("tool0");
}

Eigen::Vector3d tipOf(const Eigen::Isometry3d &tool0)
{
    return tool0.translation() + tool0.linear().col(2) * PEN_LENGTH;
}

Eigen::Isometry3d virtualTool0()
{
    return virtualState->getGlobalLinkTransform("tool0");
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
    // tip = tool0 + z * PEN_LENGTH
    T.translation() = tip - z * PEN_LENGTH;
    return toPoseMsg(T);
}

// same orientation, position moved by `offset`
geometry_msgs::msg::Pose shiftedPose(geometry_msgs::msg::Pose p, const Eigen::Vector3d &offset)
{
    p.position.x += offset.x();
    p.position.y += offset.y();
    p.position.z += offset.z();
    return p;
}

bool ikReachable(const geometry_msgs::msg::Pose &pose)
{
    moveit::core::RobotState st(*virtualState);
    return st.setFromIK(jointGroup, pose, "tool0", IK_TIMEOUT);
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

// orients the polyline along +u, marks EDGE / ROI zones and adds the
// run-in / run-out (beyond the patch border: AIR, continuing the end tangent)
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
    const double L = s.back();

    // no scan region left after the margins -> nothing to scan
    if(L <= 2.0 * EDGE_MARGIN)
        return piece;

    const double startS = std::max(0.0, EDGE_MARGIN - RUN_IN);
    const double endS = std::min(L, L - EDGE_MARGIN + RUN_IN);
    const double extra = std::max(0.0, RUN_IN - EDGE_MARGIN);
    const int nExt = static_cast<int>(std::lround(extra / SAMPLE_DS));

    auto tangent = [&](std::size_t a, std::size_t b, const Eigen::Vector3d &n)
    {
        Eigen::Vector3d t = pts[b].p - pts[a].p;
        t -= t.dot(n) * n;
        return Eigen::Vector3d(t.normalized());
    };

    const Eigen::Vector3d n0 = pts.front().n;
    const Eigen::Vector3d n1 = pts.back().n;
    const Eigen::Vector3d t0 = tangent(0, 1, n0);
    const Eigen::Vector3d t1 = tangent(pts.size() - 2, pts.size() - 1, n1);

    for(int k = nExt; k >= 1; --k)
    {
        piece.pos.push_back(pts.front().p - t0 * (k * SAMPLE_DS));
        piece.nrm.push_back(n0);
        piece.zone.push_back(Zone::AIR);
    }

    for(std::size_t i = 0; i < pts.size(); ++i)
    {
        if(s[i] < startS - 1e-9 || s[i] > endS + 1e-9)
            continue;
        const bool edge = s[i] < EDGE_MARGIN - 1e-9 || s[i] > L - EDGE_MARGIN + 1e-9;
        piece.pos.push_back(pts[i].p);
        piece.nrm.push_back(pts[i].n);
        piece.zone.push_back(edge ? Zone::EDGE : Zone::ROI);
    }

    for(int k = 1; k <= nExt; ++k)
    {
        piece.pos.push_back(pts.back().p + t1 * (k * SAMPLE_DS));
        piece.nrm.push_back(n1);
        piece.zone.push_back(Zone::AIR);
    }

    return piece;
}

// first and last line EDGE_MARGIN inside the border, spacing <= INDEX_STEP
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
    if(range < 0.0)
    {
        RCLCPP_WARN(logger, "patch %d is narrower than 2*EDGE_MARGIN -> no lines", patch.id);
        return;
    }

    int lineCount = 1;
    double spacing = INDEX_STEP;
    if(range > 1e-9)
    {
        lineCount = static_cast<int>(std::ceil(range / INDEX_STEP - 1e-9)) + 1;
        spacing = range / (lineCount - 1);
    }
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

bool planTransferOMPL(const geometry_msgs::msg::Pose &target, moveit_msgs::msg::RobotTrajectory &traj)
{
    gripper_group_interface->setStartState(*virtualState);
    gripper_group_interface->setPoseTarget(target);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const bool ok = static_cast<bool>(gripper_group_interface->plan(plan));
    gripper_group_interface->clearPoseTargets();
    if(!ok || plan.trajectory.joint_trajectory.points.empty())
        return false;
    traj = plan.trajectory;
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

// lift JUMP_LIFT away from the surface at the current virtual pose
bool planLift(std::vector<Segment> &out)
{
    const Eigen::Isometry3d T = virtualTool0();
    const Eigen::Vector3d normal = -T.linear().col(2);
    const geometry_msgs::msg::Pose up = shiftedPose(toPoseMsg(T), normal * JUMP_LIFT);

    Segment seg;
    seg.targetPose = up;
    seg.type = "LIFT";
    if(planCartesianFull(up, seg.trajectory))
    {
        retimeByTipArcLength(seg.trajectory, JUMP_SPEED);
        seg.note = "lift";
    }
    else if(planTransferOMPL(up, seg.trajectory))
    {
        seg.note = "lift_ompl";
    }
    else
    {
        return false;
    }
    stageSegment(seg, out);
    return true;
}

// lift (if on the surface) -> move above target -> lower onto target
bool planApproach(const geometry_msgs::msg::Pose &target,
                  const Eigen::Vector3d &targetNormal,
                  std::vector<Segment> &out)
{
    if(robotOnSurface && !planLift(out))
        return false;

    const geometry_msgs::msg::Pose above = shiftedPose(target, targetNormal * JUMP_LIFT);

    Segment transfer;
    transfer.targetPose = above;
    transfer.type = "LIFT";
    if(planCartesianFull(above, transfer.trajectory))
    {
        retimeByTipArcLength(transfer.trajectory, JUMP_SPEED);
        transfer.note = "transfer";
    }
    else if(planTransferOMPL(above, transfer.trajectory))
    {
        transfer.note = "transfer_ompl";
    }
    else
    {
        return false;
    }
    stageSegment(transfer, out);

    Segment lower;
    lower.targetPose = target;
    lower.type = "LIFT";
    lower.note = "lower";
    if(!planCartesianFull(target, lower.trajectory))
        return false;
    retimeByTipArcLength(lower.trajectory, JUMP_SPEED);
    stageSegment(lower, out);
    return true;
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

    int lastRoi = -1;
    for(int i = 0; i < M; ++i)
        if(zone[i] == Zone::ROI)
            lastRoi = i;

    std::vector<char> covered(M, 0);
    const int skip = std::max(1, static_cast<int>(std::lround(RESTART_SKIP / SAMPLE_DS)));

    int i = 0;
    while(rclcpp::ok() && i < M - 1 && i <= lastRoi)
    {
        // cheap check first, OMPL/Cartesian planning is expensive
        if(!ikReachable(poses[i]))
        {
            i += skip;
            continue;
        }

        const auto savedState = std::make_shared<moveit::core::RobotState>(*virtualState);
        const bool savedOnSurface = robotOnSurface;
        auto restore = [&]()
        {
            virtualState = std::make_shared<moveit::core::RobotState>(*savedState);
            robotOnSurface = savedOnSurface;
        };

        std::vector<Segment> approach;
        if(!planApproach(poses[i], nrm[i], approach))
        {
            restore();
            i += skip;
            continue;
        }

        Segment line;
        line.type = "SCAN";
        line.targetPose = poses.back();
        bool truncated = false;
        const std::vector<geometry_msgs::msg::Pose> linePoses(poses.begin() + i, poses.end());
        const double fraction = planCartesian(linePoses, line.trajectory, truncated);
        auto &pts = line.trajectory.joint_trajectory.points;
        if(fraction <= 0.0 || pts.size() < 2)
        {
            restore();
            i += skip;
            continue;
        }

        const TimingInfo timing = retimeByTipArcLength(line.trajectory, SCAN_SPEED);
        if(!timing.ok)
        {
            restore();
            i += skip;
            continue;
        }

        // trajectory point -> nearest line sample (monotonic search)
        std::vector<int> sampleOf(pts.size(), i);
        int cur = i;
        for(std::size_t k = 0; k < pts.size(); ++k)
        {
            int best = cur;
            double bestD = std::numeric_limits<double>::infinity();
            for(int m = cur; m < std::min(M, cur + 50); ++m)
            {
                const double d = (timing.tips[k] - pos[m]).norm();
                if(d < bestD)
                {
                    bestD = d;
                    best = m;
                }
            }
            sampleOf[k] = best;
            cur = best;
        }
        const int reached = sampleOf.back();

        if(reached - i < MIN_PROGRESS_SAMPLES)
        {
            restore();
            i += skip;
            continue;
        }

        // commit approach + scan line
        for(const auto &seg : approach)
            commitSegment(plan, seg, lineId, true);
        setVirtualState(pts.back().positions);
        commitScanLine(plan, line, timing, sampleOf, zone, lineId);
        robotOnSurface = true;

        for(int m = i; m <= reached; ++m)
            covered[m] = 1;

        if(reached >= lastRoi)
            break;                  // only edge / air left -> no restart needed

        RCLCPP_WARN(logger, "patch %d line %d: unreachable after sample %d/%d, restarting further on",
                    patch.id, lineId, reached, M);
        i = reached + skip;
    }

    // log uncovered parts of the scan region and count the covered area
    int coveredRoi = 0;
    int run = -1;
    for(int m = 0; m <= M; ++m)
    {
        const bool uncoveredRoi = (m < M) && zone[m] == Zone::ROI && !covered[m];
        if(m < M && zone[m] == Zone::ROI && covered[m])
            coveredRoi++;

        if(uncoveredRoi && run < 0)
        {
            run = m;
        }
        else if(!uncoveredRoi && run >= 0)
        {
            const double lengthMm = (m - run) * SAMPLE_DS * 1000.0;
            plan.log.push_back({plan.patchId, lineId, "UNCOVERED", plan.clock, plan.clock, pos[run],
                                "length_mm=" + std::to_string(lengthMm)});
            run = -1;
        }
    }
    plan.coveredArea += coveredRoi * SAMPLE_DS * patch.lineSpacing;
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
StartChoice chooseNextPatch(const std::vector<Patch> &patches, const std::vector<int> &todo)
{
    const Eigen::Vector3d tip = tipOf(virtualTool0());
    StartChoice best;

    for(int idx : todo)
    {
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

    for(int k = 0; k < n && rclcpp::ok(); ++k)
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

    // leave the patch lifted
    if(robotOnSurface)
    {
        std::vector<Segment> lift;
        if(planLift(lift))
        {
            for(const auto &seg : lift)
                commitSegment(plan, seg, -1, true);
            robotOnSurface = false;
        }
        else
        {
            RCLCPP_ERROR(logger, "patch %d: final lift could not be planned", patch.id);
        }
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
                   bool &executionAttempted)
{
    auto logger = rclcpp::get_logger("rasterScan");

    /* ---------------- planner state ---------------- */

    auto current = gripper_group_interface->getCurrentState(2.0);
    if(!current)
    {
        RCLCPP_ERROR(logger, "Could not get the current robot state");
        return false;
    }
    virtualState = std::make_shared<moveit::core::RobotState>(*current);
    jointGroup = virtualState->getJointModelGroup(gripper_group_interface->getName());
    if(jointGroup == nullptr)
    {
        RCLCPP_ERROR(logger, "Joint model group %s not found", gripper_group_interface->getName().c_str());
        return false;
    }

    jointVelLimit.clear();
    const auto model = gripper_group_interface->getRobotModel();
    for(const auto &name : jointGroup->getVariableNames())
    {
        const auto &bounds = model->getVariableBounds(name);
        const double vmax = bounds.velocity_bounded_ ? bounds.max_velocity_ : 1.0;
        jointVelLimit[name] = JOINT_VEL_SCALE * vmax;
    }
    robotOnSurface = false;

    RCLCPP_WARN(logger, "RASTER MODE (%s): INDEX_STEP=%.1f mm, SCAN_SPEED=%.1f mm/s",
                RASTER_TEST_MODE ? "TEST" : "REAL", INDEX_STEP * 1000.0, SCAN_SPEED * 1000.0);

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

    while(!todo.empty() && rclcpp::ok())
    {
        const StartChoice choice = chooseNextPatch(patches, todo);
        if(choice.patchIndex < 0)
            break;

        RCLCPP_WARN(logger, "planning patch %d (start %.0f mm away, %s line, direction %+d)",
                    choice.patchIndex, choice.distance * 1000.0,
                    choice.fromLastLine ? "last" : "first", choice.direction);

        PatchPlan plan = planPatch(patches[choice.patchIndex], choice.fromLastLine, choice.direction);
        writeSegmentLog(plan);

        const Patch &patch = patches[choice.patchIndex];
        RCLCPP_WARN(logger, "patch %d planned: %zu segments, %.1f s, covered %.1f%% of patch area",
                    patch.id, plan.waypoints.size(), plan.clock,
                    100.0 * plan.coveredArea / patch.area);

        plans.push_back(plan);
        todo.erase(std::remove(todo.begin(), todo.end(), choice.patchIndex), todo.end());
    }

    double coveredArea = 0.0;
    double totalDuration = 0.0;
    for(const auto &plan : plans)
    {
        coveredArea += plan.coveredArea;
        totalDuration += plan.clock;
    }
    const float coveragePercent = static_cast<float>(100.0 * coveredArea / totalArea);

    RCLCPP_WARN(logger,
        "RASTER PLANNING FINISHED: %zu patches, scan area coverage %.1f%% "
        "(edge margins never count as covered), total duration %.1f min, planning took %.1f s",
        plans.size(), coveragePercent, totalDuration / 60.0,
        std::chrono::duration<double>(std::chrono::steady_clock::now() - planningStart).count());

    gripper_group_interface->setStartStateToCurrentState();

    /* ---------------- execution, patch by patch ---------------- */

    if(!confirmPathExecution(coveragePercent))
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
        if(!executePlannedPath(plan.waypoints, csv))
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
