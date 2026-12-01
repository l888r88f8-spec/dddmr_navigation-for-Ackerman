#include "local_planner/mppi_gpu_local_grid.h"

#include <memory>
#include <string>
#include <vector>

namespace local_planner
{
namespace
{

constexpr const char * kNoCudaReason =
  "local_planner was built without CUDA: nvcc/CUDAToolkit was not found at "
  "configure time; MppiGpuLocalGrid has no CPU fallback";

class MppiGpuLocalGridStub final : public MppiGpuLocalGrid
{
public:
  bool available(std::string * reason = nullptr) const override
  {
    if(reason != nullptr){
      *reason = kNoCudaReason;
    }
    return false;
  }

  bool configure(
    const MppiGpuLocalGridConfig &,
    std::string & error) override
  {
    error = kNoCudaReason;
    return false;
  }

  bool reset(std::string & error) override
  {
    error = kNoCudaReason;
    return false;
  }

  bool update(
    const std::vector<MppiGpuPoint3f> &,
    const MppiGpuPoint3f &,
    const MppiGpuPose3d &,
    double,
    std::string & error) override
  {
    error = kNoCudaReason;
    return false;
  }

  MppiPlanarObstacleGridView devicePlanarView() const override
  {
    return MppiPlanarObstacleGridView{};
  }

  bool downloadPlanarGrid(
    MppiPlanarObstacleGrid & grid,
    std::string & error,
    bool) const override
  {
    grid = MppiPlanarObstacleGrid{};
    error = kNoCudaReason;
    return false;
  }

  bool downloadDebugClouds(
    std::vector<MppiGpuPoint3f> & ground_points,
    std::vector<MppiGpuPoint3f> & obstacle_points,
    std::string & error) const override
  {
    ground_points.clear();
    obstacle_points.clear();
    error = kNoCudaReason;
    return false;
  }

  MppiGpuLocalGridStats lastStats() const override
  {
    return MppiGpuLocalGridStats{};
  }
};

}  // namespace

std::unique_ptr<MppiGpuLocalGrid> makeMppiGpuLocalGrid()
{
  return std::make_unique<MppiGpuLocalGridStub>();
}

}  // namespace local_planner
