#include "local_planner/mppi_environment_backend.h"

namespace local_planner {

const char* toString(const MppiEnvironmentBackend value) {
  switch (value) {
    case MppiEnvironmentBackend::kLegacyPoints:
      return "legacy_points";
    case MppiEnvironmentBackend::kTiltedPlane2D:
      return "tilted_plane_2d";
    case MppiEnvironmentBackend::kGpuLocalGrid:
      return "gpu_local_grid";
  }
  return "legacy_points";
}

const char* mppiEnvironmentBackendParameterName() {
  return "mppi.environment_backend";
}

bool parseMppiEnvironmentBackend(const std::string& value,
                                 MppiEnvironmentBackend* backend) {
  if (backend == nullptr) {
    return false;
  }
  if (value == "legacy_points") {
    *backend = MppiEnvironmentBackend::kLegacyPoints;
    return true;
  }
  if (value == "tilted_plane_2d") {
    *backend = MppiEnvironmentBackend::kTiltedPlane2D;
    return true;
  }
  if (value == "gpu_local_grid") {
    *backend = MppiEnvironmentBackend::kGpuLocalGrid;
    return true;
  }
  return false;
}

}  // namespace local_planner
