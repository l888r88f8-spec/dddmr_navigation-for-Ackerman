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

#include "grid_global_planner/corridor_builder.h"
#include <cstdint>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace grid_global_planner
{

CorridorBuilder::CorridorBuilder(CorridorOptions options)
: options_(std::move(options)) {}

bool CorridorBuilder::ValidateOptions(std::string * detail) const
{
  const auto reject = [detail](const std::string & message) {
      if (detail != nullptr) {
        *detail = message;
      }
      return false;
    };
  if (!std::isfinite(options_.initial_margin_m) ||
    options_.initial_margin_m < 0.0)
  {
    return reject("initial_margin_m must be finite and non-negative");
  }
  if (!std::isfinite(options_.margin_step_m) ||
    options_.margin_step_m < 0.0)
  {
    return reject("margin_step_m must be finite and non-negative");
  }
  if (!std::isfinite(options_.start_turnaround_radius_m) ||
    options_.start_turnaround_radius_m < 0.0)
  {
    return reject(
            "start_turnaround_radius_m must be finite and non-negative");
  }
  if (options_.max_corridor_cells == 0) {
    return reject("max_corridor_cells must be positive");
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

std::vector<double> CorridorBuilder::MarginSchedule() const
{
  std::vector<double> margins;
  if (!ValidateOptions(nullptr)) {
    return margins;
  }
  margins.reserve(options_.max_enlargements + 1);
  margins.push_back(options_.initial_margin_m);
  for (std::size_t step = 0; step < options_.max_enlargements; ++step) {
    const double margin =
      options_.initial_margin_m +
      options_.margin_step_m * static_cast<double>(step + 1);
    if (!std::isfinite(margin)) {
      break;
    }
    margins.push_back(margin);
  }
  return margins;
}

Corridor CorridorBuilder::BuildAroundCoarseRoute(
  const TerrainSnapshot & terrain, const CoarseTerrainMap & coarse,
  const std::vector<CoarseSurfaceId> & route, double margin_m) const
{
  return BuildAroundCoarseRoute(
    terrain, coarse, route, margin_m, CorridorStartTurnaround{});
}

Corridor CorridorBuilder::BuildAroundCoarseRoute(
  const TerrainSnapshot & terrain, const CoarseTerrainMap & coarse,
  const std::vector<CoarseSurfaceId> & route, double margin_m,
  const CorridorStartTurnaround & start_turnaround,
  bool * start_turnaround_applied) const
{
  if (start_turnaround_applied != nullptr) {
    *start_turnaround_applied = false;
  }
  Corridor corridor;
  corridor.margin_m = margin_m;
  if (!ValidateOptions(nullptr) || !terrain.IsUsable() ||
    !coarse.IsUsable() || route.empty())
  {
    return corridor;
  }
  if (coarse.metadata().revision != terrain.revision() ||
    coarse.fine_resolution() != terrain.resolution() ||
    coarse.origin_x() != terrain.origin_x() ||
    coarse.origin_y() != terrain.origin_y())
  {
    return corridor;
  }
  std::vector<FineCellIndex> seeds;
  seeds.reserve(route.size());
  for (const CoarseSurfaceId id : route) {
    const CoarseSurfaceSummary * surface = coarse.FindSurface(id);
    if (surface == nullptr) {
      continue;
    }
    for (const TerrainNodeId fine_node : surface->fine_nodes) {
      const TerrainNode * node = terrain.FindNode(fine_node);
      if (node != nullptr) {
        seeds.push_back(node->cell);
      }
    }
  }

  // Derive the route's stable initial tangent from the first usable coarse
  // representative. Only the first representative that reaches the baseline
  // decides the tangent; later surfaces must not hide an initially backward
  // route.
  Point3 start_turnaround_center{};
  double start_turnaround_radius_m = 0.0;
  if (std::isfinite(start_turnaround.radius_m) &&
    start_turnaround.radius_m > 0.0 &&
    !start_turnaround.allow_reverse &&
    start_turnaround.start.IsFinite() &&
    std::isfinite(start_turnaround.start_heading))
  {
    constexpr double kMinTangentBaselineM = 0.8;
    constexpr std::size_t kMaxTangentLookaheadSurfaces = 32;
    const CoarseSurfaceSummary * first_surface = nullptr;
    std::size_t first_index = route.size();
    for (std::size_t index = 0; index < route.size(); ++index) {
      const CoarseSurfaceSummary * surface = coarse.FindSurface(route[index]);
      if (surface != nullptr && surface->representative.IsFinite()) {
        first_surface = surface;
        first_index = index;
        break;
      }
    }
    if (first_surface != nullptr) {
      const double heading_x = std::cos(start_turnaround.start_heading);
      const double heading_y = std::sin(start_turnaround.start_heading);
      const std::size_t lookahead_limit = std::min(
        route.size(), first_index + kMaxTangentLookaheadSurfaces + 1);
      for (std::size_t index = first_index + 1;
        index < lookahead_limit; ++index)
      {
        const CoarseSurfaceSummary * next_surface =
          coarse.FindSurface(route[index]);
        if (next_surface == nullptr ||
          !next_surface->representative.IsFinite())
        {
          continue;
        }
        const double tangent_x =
          next_surface->representative.x - first_surface->representative.x;
        const double tangent_y =
          next_surface->representative.y - first_surface->representative.y;
        const double baseline_m = std::hypot(tangent_x, tangent_y);
        if (!std::isfinite(baseline_m) ||
          baseline_m < kMinTangentBaselineM)
        {
          continue;
        }
        if (tangent_x * heading_x + tangent_y * heading_y < 0.0) {
          start_turnaround_center = start_turnaround.start;
          start_turnaround_radius_m = start_turnaround.radius_m;
        }
        break;
      }
    }
  }

  const Point3 * center =
    start_turnaround_radius_m > 0.0 ? &start_turnaround_center : nullptr;
  corridor = BuildFromCells(
    terrain, seeds, margin_m, center, start_turnaround_radius_m,
    start_turnaround_applied);
  return corridor;
}

Corridor CorridorBuilder::BuildAroundPoses(
  const TerrainSnapshot & terrain,
  const std::vector<Point3> & poses,
  double margin_m,
  const Point3 * start_turnaround_center,
  double start_turnaround_radius_m) const
{
  Corridor corridor;
  corridor.margin_m = margin_m;
  if (!ValidateOptions(nullptr) || !terrain.IsUsable()) {
    return corridor;
  }
  std::vector<FineCellIndex> seeds;
  seeds.reserve(poses.size());
  for (const Point3 & pose : poses) {
    if (!pose.IsFinite()) {
      continue;
    }
    const auto cell = FineCellOf(
      pose, terrain.origin_x(), terrain.origin_y(),
      terrain.resolution());
    if (cell.has_value()) {
      seeds.push_back(*cell);
    }
  }
  return BuildFromCells(
    terrain, seeds, margin_m, start_turnaround_center,
    start_turnaround_radius_m);
}

Corridor CorridorBuilder::BuildAroundCells(
  const TerrainSnapshot & terrain, const std::vector<FineCellIndex> & cells,
  double margin_m) const
{
  Corridor corridor;
  corridor.margin_m = margin_m;
  if (!ValidateOptions(nullptr) || !terrain.IsUsable()) {
    return corridor;
  }
  return BuildFromCells(terrain, cells, margin_m);
}

Corridor CorridorBuilder::BuildFromCells(
  const TerrainSnapshot & terrain, const std::vector<FineCellIndex> & seeds,
  double margin_m, const Point3 * start_turnaround_center,
  double start_turnaround_radius_m,
  bool * start_turnaround_applied) const
{
  if (start_turnaround_applied != nullptr) {
    *start_turnaround_applied = false;
  }
  Corridor corridor;
  corridor.margin_m = margin_m;
  if (seeds.empty() || !std::isfinite(margin_m) || margin_m < 0.0) {
    return corridor;
  }
  const double raw_radius = margin_m / terrain.resolution();
  if (!std::isfinite(raw_radius)) {
    corridor.truncated = true;
    return corridor;
  }
  const auto radius =
    static_cast<std::int64_t>(std::ceil(std::max(0.0, raw_radius)));
  std::unordered_set<FineCellIndex, FineCellIndexHash> unique_cells;
  unique_cells.reserve(std::min(options_.max_corridor_cells, seeds.size() * 16));
  for (const FineCellIndex & seed : seeds) {
    for (std::int64_t dx = -radius; dx <= radius; ++dx) {
      for (std::int64_t dy = -radius; dy <= radius; ++dy) {
        const FineCellIndex cell{seed.x + dx, seed.y + dy};
        if (!IsSafeFineCell(cell)) {
          continue;
        }
        if (unique_cells.size() >= options_.max_corridor_cells) {
          corridor.truncated = true;
          break;
        }
        unique_cells.insert(cell);
      }
      if (corridor.truncated) {
        break;
      }
    }
    if (corridor.truncated) {
      break;
    }
  }
  bool disk_applied = false;
  if (start_turnaround_center != nullptr &&
    std::isfinite(start_turnaround_radius_m) &&
    start_turnaround_radius_m > 0.0 &&
    start_turnaround_center->IsFinite())
  {
    const auto center_cell = FineCellOf(
      *start_turnaround_center, terrain.origin_x(), terrain.origin_y(),
      terrain.resolution());
    if (center_cell.has_value()) {
      const double raw_disk_radius =
        start_turnaround_radius_m / terrain.resolution();
      // The disk must stay bounded by the same cell budget as the base route.
      // A radius whose bounding square alone exceeds that budget is reported as
      // truncated instead of attempting an unbounded loop.
      const double max_radius_cells =
        std::sqrt(static_cast<double>(options_.max_corridor_cells)) / 2.0;
      if (!std::isfinite(raw_disk_radius) || raw_disk_radius > max_radius_cells) {
        corridor.truncated = true;
      } else {
        const auto disk_radius =
          static_cast<std::int64_t>(std::ceil(raw_disk_radius));
        const double radius_sq =
          start_turnaround_radius_m * start_turnaround_radius_m;
        for (std::int64_t dx = -disk_radius;
          dx <= disk_radius && !corridor.truncated; ++dx)
        {
          for (std::int64_t dy = -disk_radius;
            dy <= disk_radius; ++dy)
          {
            const FineCellIndex cell{
              center_cell->x + dx, center_cell->y + dy};
            if (!IsSafeFineCell(cell)) {
              continue;
            }
            const Point3 cell_center = FineCellCenter(
              cell, terrain.origin_x(), terrain.origin_y(),
              terrain.resolution());
            const double offset_x =
              cell_center.x - start_turnaround_center->x;
            const double offset_y =
              cell_center.y - start_turnaround_center->y;
            if (offset_x * offset_x + offset_y * offset_y > radius_sq) {
              continue;
            }
            if (unique_cells.size() >= options_.max_corridor_cells) {
              corridor.truncated = true;
              break;
            }
            unique_cells.insert(cell);
            disk_applied = true;
          }
        }
      }
    }
  }
  if (start_turnaround_applied != nullptr) {
    *start_turnaround_applied = disk_applied;
  }
  corridor.cells.assign(unique_cells.begin(), unique_cells.end());
  std::sort(corridor.cells.begin(), corridor.cells.end());
  return corridor;
}

}  // namespace grid_global_planner
