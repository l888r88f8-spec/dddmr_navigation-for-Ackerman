#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "local_planner/mppi_planar_obstacles.h"

namespace local_planner
{

struct MppiGpuPoint3f
{
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
};

// Rigid transform map <- base_link with row-major 3x3 rotation matrix.
struct MppiGpuPose3d
{
  double translation[3]{0.0, 0.0, 0.0};
  double rotation[9]{
    1.0, 0.0, 0.0,
    0.0, 1.0, 0.0,
    0.0, 0.0, 1.0};
};

struct MppiGpuLocalGridConfig
{
  double voxel_size = 0.10;
  int window_x = 160;
  int window_y = 160;
  int window_z = 40;
  double max_range = 8.0;
  float hit_log_odds = 0.85f;
  float miss_log_odds = -0.45f;
  float min_log_odds = -2.0f;
  float max_log_odds = 3.5f;
  float occupied_threshold = 0.40f;
  double blind_zone_radius = 2.0;
  double visible_ttl = 0.8;
  double blind_ttl = 3.5;
  double clear_stop_margin = 0.15;
  double base_contact_height = 0.22;
  double ground_seed_radius = 2.5;
  double ground_seed_z_tolerance = 0.18;
  double max_ground_slope_deg = 38.0;
  double ground_slope_slack = 0.035;
  double max_step_height = 0.20;
  double max_ground_run_thickness = 0.22;
  double obstacle_min_height = 0.15;
  double obstacle_max_height = 1.50;
  int min_obstacle_neighbors = 1;
  int polar_num_sectors = 180;
  double polar_bin_size = 0.10;
  double planar_min_z = -1.0;
  double planar_max_z = 1.5;
  double planar_cell_size = 0.10;
  int planar_cells_x = 160;
  int planar_cells_y = 160;
};

struct MppiGpuLocalGridStats
{
  double upload_ms = -1.0;
  double raycast_ms = -1.0;
  double ground_ms = -1.0;
  double planar_edt_ms = -1.0;
  double total_ms = -1.0;
  std::size_t input_points = 0;
  std::size_t active_occupied_voxels = 0;
  std::size_t ground_cells = 0;
  std::size_t obstacle_voxels = 0;
  std::size_t planar_obstacle_points = 0;
};

// Resident GPU 3D rolling occupancy grid + slope-aware 2.5D ground segmentation +
// frozen base_link planar obstacle grid and 2D exact Euclidean distance field.
class MppiGpuLocalGrid
{
public:
  virtual ~MppiGpuLocalGrid() = default;

  virtual bool available(std::string * reason = nullptr) const = 0;

  virtual bool configure(
    const MppiGpuLocalGridConfig & config,
    std::string & error) = 0;

  virtual bool reset(std::string & error) = 0;

  virtual bool update(
    const std::vector<MppiGpuPoint3f> & map_points,
    const MppiGpuPoint3f & sensor_origin_map,
    const MppiGpuPose3d & base_pose_map,
    double stamp_sec,
    std::string & error) = 0;

  virtual MppiPlanarObstacleGridView devicePlanarView() const = 0;

  virtual bool downloadPlanarGrid(
    MppiPlanarObstacleGrid & grid,
    std::string & error,
    bool include_distance_field = true) const = 0;

  virtual bool downloadDebugClouds(
    std::vector<MppiGpuPoint3f> & ground_points,
    std::vector<MppiGpuPoint3f> & obstacle_points,
    std::string & error) const = 0;

  virtual MppiGpuLocalGridStats lastStats() const = 0;
};

// Always returns a non-null instance. When built without CUDA or without a
// usable CUDA device, available() returns false and mutating/query calls fail
// closed with an explicit error string.
std::unique_ptr<MppiGpuLocalGrid> makeMppiGpuLocalGrid();

}  // namespace local_planner
