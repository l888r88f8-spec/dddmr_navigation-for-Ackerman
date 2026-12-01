#pragma once

#include <cstdint>
#include <string>

namespace local_planner {

// Environment source for the MPPI obstacle/traversability critic data. The
// parameter name is mppi.environment_backend. Only these exact spellings are
// accepted; unknown values are rejected instead of silently failing open to
// legacy points.
enum class MppiEnvironmentBackend : std::uint8_t {
  kLegacyPoints = 0,
  kTiltedPlane2D = 1,
  kGpuLocalGrid = 2,
};

const char* toString(MppiEnvironmentBackend value);
const char* mppiEnvironmentBackendParameterName();
bool parseMppiEnvironmentBackend(const std::string& value,
                                 MppiEnvironmentBackend* backend);

}  // namespace local_planner
