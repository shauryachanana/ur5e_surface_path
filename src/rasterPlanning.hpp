#ifndef RASTER_PLANNING_HPP
#define RASTER_PLANNING_HPP

#include "trace_cube.hpp"

#include <atomic>
#include <chrono>
#include <vector>
#include <geometry_msgs/msg/point.hpp>

constexpr double RASTER_DEFAULT_STANDOFF = 0.002;

/*
 * Raster scan mode (ros2 run ... --ros-args -p mode:=raster).
 *
 * 1. splits the mesh into patches (faces), skips the bottom and tiny patches
 * 2. plans a zig-zag raster on every patch, closest patch to the probe first
 * 3. writes scan_segments_patch<N>.csv for every planned patch
 * 4. asks for confirmation, then executes patch by patch
 *    (final_trajectory_patch<N>.csv is written by executePlannedPath)
 *
 * The arguments are main()'s performance-measurement variables, so the
 * existing TCP trace / performance summary also works in raster mode.
 *
 * returns true if a plan-only run produced a scan or execution succeeded
 */
bool runRasterScan(std::atomic<bool> &measuring,
                   std::vector<geometry_msgs::msg::Point> &tracePoints,
                   double &totalPathLength,
                   std::chrono::steady_clock::time_point &tracingStart,
                   std::chrono::steady_clock::time_point &tracingEnd,
                   bool &executionAttempted,
                   const Eigen::Isometry3d &meshPose, bool noBreakRequested);

#endif
