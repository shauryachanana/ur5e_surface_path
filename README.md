# UR5e surface tracing

This ROS 2 Jazzy package plans raster paths for eddy current inspection of flat and curved workpieces. The raster uses the collision mesh and pose of the fixed `cube` link in the MoveIt robot model. Gazebo and MoveIt load that same workpiece from the simulation launch file.

## Run in Gazebo

Install ROS 2 Jazzy, MoveIt, Gazebo Harmonic, `ur_description`, `ur_moveit_config`, and `ur_simulation_gz`. Build from the workspace root and source the result in both terminals.

```bash
colcon build --packages-select ur5e_surface_path
source install/setup.bash
ros2 launch ur5e_surface_path ur5e_cube_moveit.launch.py
```

Once Gazebo has activated the joint trajectory controller, plan a raster in a second terminal.

```bash
source install/setup.bash
ros2 run ur5e_surface_path trace_cube --ros-args \
  -p use_sim_time:=true -p raster_plan_only:=true
```

Raster is the default mode. Remove `-p raster_plan_only:=true` to review the plan and answer the execution prompt. The arm stays at its current pose during planning. By default, the first move takes the arm from its current joint positions toward the first usable scan line. The original triangle workflow is available with `-p mode:=triangles`. Between raster patches the node checks that the arm reaches the next start position before sending motion.

## View the trace in RViz

The simulation launch opens RViz with the robot, workpiece, green live tip trace, and orange flange marker. Use `gazebo_gui:=false launch_rviz:=true` to open just the RViz window. The trace accumulates in `base_link` during motion. The orange marker follows the moving `flange` frame.

To open only RViz alongside an existing simulation:

```bash
rviz2 -d "$(ros2 pkg prefix --share ur5e_surface_path)/rviz/surface_scan.rviz" \
  --ros-args -p use_sim_time:=true
```

To show a saved run as a blue line in the same display:

```bash
ros2 run ur5e_surface_path show_tcp_trace ./tcp_trace.csv
```

An RViz display added manually should use the Marker type, `/tcp_trace_marker`, and Transient Local durability. Set the fixed frame to `base_link`.

## Change the workpiece

Pass an absolute STL path and the fixture pose in the robot's world frame. This example raises the supplied bowl, whose mesh extends below its local origin.

```bash
ros2 launch ur5e_surface_path ur5e_cube_moveit.launch.py \
  workpiece_mesh:="$(ros2 pkg prefix --share ur5e_surface_path)/meshes/bowl_surface.stl" \
  workpiece_xyz:="0 0.50 0.23"
```

The supplied bowl's normals point out of the bowl. Plan the inside scan with:

```bash
ros2 run ur5e_surface_path trace_cube --ros-args \
  -p use_sim_time:=true -p raster_plan_only:=true -p raster_flip_normals:=true
```

`workpiece_mesh_scale` defaults to `0.001` for millimetre STLs. Use `1.0` for metre STLs. `workpiece_rpy` is roll, pitch and yaw in radians. Orient the mesh normals toward the probe side. Set `raster_flip_normals:=true` if the entire scan surface has reversed winding.

| ROS parameter | Default | Meaning |
| --- | --- | --- |
| `raster_standoff` | `0.002` | Distance in metres from the mesh to the probe tip along the local surface normal |
| `raster_probe_length` | `0.05` | Distance in metres from `tool0` to the probe tip along local +Z |
| `raster_scan_speed` | `0.05` | Requested probe-tip speed in metres per second |
| `raster_index_step` | `0.05` | Maximum raster line spacing in metres |
| `raster_use_scan_start` | `false` | Set true to include a planned move through the scan-ready joint pose. |
| `raster_plan_only` | `false` | Plan and write segment reports without commanding motion |

Choose the line spacing for the probe footprint and the standoff for the inspection procedure. The supplied defaults are for simulation. A physical setup needs a registered workpiece and calibrated probe offset, with the probe and fixture geometry represented in MoveIt.

## Scan without mid-line lifts

Select no-break mode when you want each connected raster piece scanned in one pass.

```bash
ros2 run ur5e_surface_path trace_cube --ros-args \
  -p use_sim_time:=true -p mode:=no_break -p raster_plan_only:=true
```

No-break mode retries individual IK failures and checks whether it can interpolate through up to five missing samples. It can accept a larger joint change when the interpolated motion stays within 0.5 mm and 2 degrees of the intended probe pose, respects joint limits, and passes collision checks. A piece is marked `UNCOVERED` if its scan region and final retraction cannot be planned as one segment. The arm still lifts between separate pieces or lines.

For a probe whose reading is invariant under rotation about its own axis, add `-p raster_free_yaw:=true` in no-break mode. This lets the planner follow the same tip targets and surface normals while changing the axial rotation. It tries to hold `wrist_3_joint` during the line whenever the resulting pose and interpolated motion pass the existing checks. Use fixed yaw for a directional probe.

The raster starts with the eligible patch whose mesh surface is nearest the `base_link` origin. If that patch has no usable scan, the planner tries the next closest patch. After the first usable patch, it orders transfers by distance from the current probe tip.

Raster transfers limit the total sweep of `shoulder_pan_joint` to 90 degrees by default. Override this in radians with `raster_transfer_pan_limit`. This applies to transfers between line pieces and patches. The optional scan-ready move uses its predefined joint target when explicitly enabled.

## Read the results

`scan_segments_patch<N>.csv` reports the planned time for each part of the raster. `SCAN` is the nominal constant-speed region. `RAMP`, `SLOWDOWN`, `EDGE`, and `LIFT` identify transition periods. `UNCOVERED` marks areas the planner could not reach. Planning skips downward-facing patches and reports estimated coverage for the eligible raster area. The probe tip follows the mesh in 1 mm surface samples, with ramps at line ends and a reduction in speed where the joints require it.

On execution, `final_trajectory_patch<N>.csv` records joint commands and `tcp_trace.csv` records observed probe-tip positions for the raster. The segment times come from the plan. Use controller feedback to synchronize actual ECT measurements.

## Authors

- Shaurya Chanana
- Arnab Roy
- Ivan Kuzmichov

## Gazebo comparison

After rebuilding and sourcing the workspace, run `bash presentation/demo.bash sim` from the package source directory. In a second sourced terminal there, run `bash presentation/demo.bash A`, `B` or `C` (one letter per run). Restart the simulation between runs. Each run gets a new directory in `~/ur5e-demo`.

A uses the current triangle mode. B and C use no-break raster scans at 5 mm spacing and 100 mm/s. B sets `raster_limit_pan:=false` to remove the extra transfer sweep and detour constraints for comparison in simulation. C uses the default 90° cap. Both retain joint bounds and collision checks. Only B and C share the same planned coverage metric.

For the earlier raster behaviour, run `bash presentation/demo.bash B raster` and `bash presentation/demo.bash C raster`. Both allow partial lines and restarts. B disables the extra transfer pan limit and C applies 90°. Omitting the final argument keeps the original demo's no-break setting.
