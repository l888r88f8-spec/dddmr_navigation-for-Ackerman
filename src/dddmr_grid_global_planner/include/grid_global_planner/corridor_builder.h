// Copyright 2026 DDDMobileRobot
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef GRID_GLOBAL_PLANNER__CORRIDOR_BUILDER_H_
#define GRID_GLOBAL_PLANNER__CORRIDOR_BUILDER_H_

#include <cstddef>
#include <string>
#include <vector>

#include "grid_global_planner/map_snapshot.h"
#include "grid_global_planner/multiresolution_map.h"
#include "grid_global_planner/terrain_types.h"

namespace grid_global_planner
{

// Corridor enlargement schedule. The initial margin must already cover the
// projected vehicle envelope; the schedule is a bounded search policy, not a
// claim that a narrow corridor is drivable.
struct CorridorOptions
{
  double initial_margin_m{0.20};
  double margin_step_m{0.20};
  std::size_t max_enlargements{3};

  // Forward-only start turnaround augmentation. When positive, a coarse-route
  // corridor is augmented with a circular neighborhood around the request start
  // if the route's stable initial tangent is more than 90 degrees away from the
  // vehicle heading and reverse motion is disabled. Zero disables the
  // augmentation so the unchanged corridor policy remains available for a
  // controlled comparison.
  double start_turnaround_radius_m{4.0};

  // Safety budget for one read-only corridor view. If exceeded the corridor is
  // marked truncated and the search must fall back instead of assuming complete
  // coverage.
  std::size_t max_corridor_cells{2'000'000};
};

// Inputs for the optional start turnaround augmentation. The default context
// deliberately disables the augmentation so the four-argument corridor
// overload keeps its previous behavior.
struct CorridorStartTurnaround
{
  Point3 start{};
  double start_heading{0.0};
  // True when the caller permits reverse motion. A forward-only search is the
  // only case that needs the turnaround neighborhood.
  bool allow_reverse{true};
  // Radius captured at search time so diagnostics reconstruct the exact mask.
  double radius_m{0.0};
};

// One read-only fine-cell corridor. No terrain data is copied.
struct Corridor
{
  std::vector<FineCellIndex> cells;
  double margin_m{0.0};
  bool truncated{false};
};

// Builds corridor views around a coarse route or a set of fine route poses. It
// never turns a coarse summary back into terrain and never promotes a coarse
// no-route result into a fine no-route result.
class CorridorBuilder
{
public:
  explicit CorridorBuilder(CorridorOptions options = {});

  const CorridorOptions & options() const noexcept {return options_;}

  bool ValidateOptions(std::string * detail = nullptr) const;

  // Bounded sequence of margins used by coarse->fine fallback.
  std::vector<double> MarginSchedule() const;

  // Builds a corridor covering all fine cells of the coarse route plus the
  // requested margin. Returns an empty corridor when the route is empty.
  Corridor BuildAroundCoarseRoute(
    const TerrainSnapshot & terrain,
    const CoarseTerrainMap & coarse,
    const std::vector<CoarseSurfaceId> & route,
    double margin_m) const;

  // Same as above, with the optional forward-only start turnaround mask. The
  // augmentation is applied only when reverse is disabled, the stable initial
  // tangent of the coarse route is more than 90 degrees away from the start
  // heading, and the base route corridor is non-empty. The output flag reports
  // whether the circular start neighborhood was actually merged.
  Corridor BuildAroundCoarseRoute(
    const TerrainSnapshot & terrain,
    const CoarseTerrainMap & coarse,
    const std::vector<CoarseSurfaceId> & route,
    double margin_m,
    const CorridorStartTurnaround & start_turnaround,
    bool * start_turnaround_applied = nullptr) const;

  // Builds a corridor around projected route poses. The optional center/radius
  // adds the same bounded circular start turnaround mask used by the coarse
  // route builder. A null center or non-positive radius keeps the legacy
  // behavior exactly.
  Corridor BuildAroundPoses(
    const TerrainSnapshot & terrain,
    const std::vector<Point3> & poses,
    double margin_m,
    const Point3 * start_turnaround_center = nullptr,
    double start_turnaround_radius_m = 0.0) const;

  // Builds a corridor around one fine-cell path.
  Corridor BuildAroundCells(
    const TerrainSnapshot & terrain,
    const std::vector<FineCellIndex> & cells,
    double margin_m) const;

private:
  Corridor BuildFromCells(
    const TerrainSnapshot & terrain,
    const std::vector<FineCellIndex> & seeds,
    double margin_m,
    const Point3 * start_turnaround_center = nullptr,
    double start_turnaround_radius_m = 0.0,
    bool * start_turnaround_applied = nullptr) const;

  CorridorOptions options_;
};

}  // namespace grid_global_planner

#endif  // GRID_GLOBAL_PLANNER__CORRIDOR_BUILDER_H_
