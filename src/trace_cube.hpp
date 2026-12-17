#ifndef TRACE_CUBE_HPP
#define TRACE_CUBE_HPP

#pragma once

#include <vector>
#include <stack>
#include <math.h>
#include <algorithm>
#include <thread>
#include <cmath>

#include <fstream> // reading files from disk
#include <chrono> //for selay of 2s
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <geometric_shapes/shapes.h> //defines what a mesh object is
#include <geometric_shapes/mesh_operations.h> //loads .stl files
#include <geometric_shapes/shape_operations.h> //mesh operations

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <unordered_map>
#include <utility>
#include <functional>
#include <numeric>

// #define DEBUGGER
#define TEMPORARY
#define MIN_DIST_TO_LIFT 5

// Distance from tool0 to the pen tip along tool0's local +Z axis [m].
// Shared by pathPlanning.cpp and rasterPlanning.cpp.
constexpr double PEN_LENGTH = 0.05;

inline const std::vector<double> SCAN_READY_JOINTS = {
    -90.0 * M_PI / 180.0,
    -110.0 * M_PI / 180.0,
    -45.0 * M_PI / 180.0,
    -110.0 * M_PI / 180.0,
    -260.0 * M_PI / 180.0,
    -180.0 * M_PI / 180.0
};

//pen tip height above the surface during a jump [m]
constexpr double JUMP_LIFT = 0.01;

extern std::ofstream visited;

struct Triangle;
extern std::vector<Triangle*> vectorOfTriangles;

extern std::shared_ptr<rclcpp::Node> node;

extern std::shared_ptr<tf2_ros::Buffer> tf_buffer;
extern std::shared_ptr<tf2_ros::TransformListener> tf_listener;

//to load mesh
extern std::string mesh_path;
extern shapes::Mesh* mesh;

//for movement planning
using moveit::planning_interface::MoveGroupInterface;
extern std::unique_ptr<moveit::planning_interface::MoveGroupInterface> gripper_group_interface;

extern std::vector<bool> traced;

extern int chosenVector;
extern std::vector<Triangle*> vectorOfTriangles;
extern std::vector<Triangle*> singleNeighbourTrangles;
extern std::vector<Triangle*> doubleNeighbourTriangles;
extern std::vector<int> branchPoints;

//will be used to detect edges
//we store 2 indeces of the triange corners (edge of a triangle) as a key and then assign it triangle's index
struct PairHash {
    std::size_t operator()(const std::pair<int,int>& p) const {
        std::size_t h1 = std::hash<int>{}(p.first);
        std::size_t h2 = std::hash<int>{}(p.second);
        return h1 ^ (h2 * 2654435761ULL);
    }
};

extern std::unordered_map<std::pair<int,int>, int, PairHash> edgeDetection;

enum class AttemptToReach{
    TRIANGLE_REACHED,
    TRIANGLE_FAILED,
    CENTER_TO_EDGE_FAILED,
    EDGE_TO_CENTER_FAILED,
    FAILED,
    EMPTY_VECTOR
};

enum class movementDirection{
    FORWARD,
    BACKWARDS
};

enum class waypointType{
    TRIANGLE,
    EDGE
};

//TODO: waypoints should store triangle pointers?
struct Waypoint {
    geometry_msgs::msg::Pose pose;
    waypointType typeOfWaypoint;
    Triangle* triangle;
    moveit_msgs::msg::RobotTrajectory trajectory;
};

extern std::stack<Waypoint> pathHistory;
extern std::stack<Waypoint> stackOfReachableWaypoints;
extern std::size_t lastUsefulWaypointCount;

struct Edge {
    int v1, v2 = 0;
    float centreOfEdge[3] = {0, 0, 0};

    void normalizeEdge(const int firstCorner, const int secondCorner){
        if(secondCorner > firstCorner){
            v1 = secondCorner;
            v2 = firstCorner;
        } else{
            v1 = firstCorner;
            v2 = secondCorner;
        }
        return;
    }
};

struct Triangle{
    //corners
    float x[3] = {0, 0, 0};
    float y[3] = {0, 0, 0};
    float z[3] = {0, 0, 0};

    //centre of the triangle
    float centreOfTriangle[3] = {0,0,0};
    //normal of the triangle
    float normal_x = 0, normal_y = 0, normal_z = 0;

    //three pair of xyz = edges
    Edge* triangleEdges[3];
    //neighbours
    std::vector<int> myNeighbours = std::vector<int>(3, -1);
    //vars to not trace triangle multiple times
    int unreachableCounter = 0;
    bool traced = false;

    std::vector<bool> neighbourFailed = std::vector<bool>(3, false);

    int myIndex = 0;

    int getValidNeighbours(){
        int numbOfNeigh = 0;
        for(int i = 0; i<(int)myNeighbours.size(); i++){
            if((myNeighbours[i] != -1) && 
            (vectorOfTriangles[myNeighbours[i]]->traced == false) &&
            (vectorOfTriangles[myNeighbours[i]]->unreachableCounter < 3) &&
            !neighbourFailed[i]){
                numbOfNeigh++;
            }
        }
        return numbOfNeigh;
    }

    void calculateTriangleNormal(const int index){
        //its an array of x1y1z1x2y2z2x3y3z3...
        normal_x = mesh->triangle_normals[index*3 + 0];
        normal_y = mesh->triangle_normals[index*3 + 1];
        normal_z = mesh->triangle_normals[index*3 + 2];
    }

    void findNeighbours(const std::pair<int, int> key, const int  arrayIndex){
        auto value = edgeDetection.find(key);
        if(value == edgeDetection.end()){
            myNeighbours[arrayIndex] = -1;
            edgeDetection[key] = myIndex;
        }else if(value->second == myIndex){
            //just a temporary solution to not store its own index as the neighbour
            myIndex = myIndex;
        }else{
            myNeighbours[arrayIndex] = value->second;
            Triangle* other = vectorOfTriangles[value->second];
            for(int j = 0; j<3; j++){
                if(other->triangleEdges[j]->v1 == key.first &&
                other->triangleEdges[j]->v2 == key.second){
                    other->myNeighbours[j] = myIndex;
                    break;
                }
            }
        }
        return;
    }
};

struct BranchCandidate{
    Triangle* triangle;
    int pathDistance;
};

//the complete, already-decided sequence of triangles to visit, filled in
//during the planning pass and left untouched during execution
extern std::vector<Triangle> plannedPath;

void triangleExtraction();

float distanceToTCP(Triangle* triangle);
//converts the (stack-ordered, most-recent-first) planning history into the
//chronological sequence it was produced in, without consuming pathHistory
std::vector<Waypoint> extractOrderedPath(std::stack<Waypoint> stackCopy);
//fraction of the mesh's triangles that the planned path actually visits
float computeCoveragePercent(const std::vector<Triangle> &plannedPathVec);
//shows the coverage percentage and asks the operator to confirm (Y) or cancel (N)
bool confirmPathExecution(float coveragePercent, const char *coverageUnit = "surface triangles");
//replays the already-planned, already-verified trajectories in order;
//performs no planning/decision logic of its own
//csvFilename: where the combined trajectory is dumped for offline replay
bool executePlannedPath(const std::vector<Waypoint> &orderedWaypoints,
                        const std::string &csvFilename = "final_trajectory.csv",
                        bool waitForStart = false);

void init();
void goHome();
bool getTCPpose();
void getTCPorientation(double* TCPorientation);
void attemptToReachNextClosest();

geometry_msgs::msg::Pose poseFor(Triangle* triangle);
void targetPose(Triangle* triangle);
geometry_msgs::msg::Pose liftedPose(Triangle* triangle);

void getClosestTriangle();
bool goBackOnHistory();
void markAttemptFailed();
bool moveToPoint(movementDirection movementDir = movementDirection::FORWARD, waypointType waypoint = waypointType::TRIANGLE, const std::vector<geometry_msgs::msg::Pose> &viaPoses = {});
bool moveToPointWithPenRotation();
void triangleWithLeastNeighbours();
void edgePoseWithOldOrient();
void getBranchCandidates();
bool planOMPLPose();
void rememberBranchPoint();
void edgeTipPose();
void restoreVirtualStartState();

#endif
