#include "local_planner/mppi_gpu_local_grid.h"

#include <cuda_runtime.h>
#include <math_constants.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace local_planner
{
namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr float kPiF = 3.14159265358979323846f;
constexpr uint8_t kLabelUnknown = 0;
constexpr uint8_t kLabelGround = 1;
constexpr uint8_t kPointIgnore = 0;
constexpr uint8_t kPointGround = 1;
constexpr uint8_t kPointObstacle = 2;
constexpr unsigned long long kEmptyMinZR = 0xffffffffffffffffull;
constexpr unsigned int kScanBlockSize = 256u;

__device__ inline unsigned int floatToOrderedUint(const float f)
{
  const unsigned int u = __float_as_uint(f);
  return (u & 0x80000000u) ? ~u : (u | 0x80000000u);
}

__device__ inline float orderedUintToFloat(unsigned int u)
{
  u = (u & 0x80000000u) ? (u & 0x7fffffffu) : ~u;
  return __uint_as_float(u);
}

bool checkCuda(const cudaError_t status, const char * op, std::string & error)
{
  if(status == cudaSuccess){
    return true;
  }
  std::ostringstream ss;
  ss << "CUDA " << op << " failed: " << cudaGetErrorString(status) <<
    " (" << static_cast<int>(status) << ")";
  error = ss.str();
  cudaGetLastError();
  return false;
}

template<typename T>
bool ensureCapacity(
  T * & ptr,
  std::size_t & capacity,
  const std::size_t needed,
  std::string & error)
{
  if(needed <= capacity){
    return true;
  }
  if(ptr != nullptr){
    if(!checkCuda(cudaFree(ptr), "cudaFree", error)){
      ptr = nullptr;
      capacity = 0;
      return false;
    }
    ptr = nullptr;
    capacity = 0;
  }
  if(needed == 0){
    return true;
  }
  void * allocated = nullptr;
  if(!checkCuda(cudaMalloc(&allocated, needed * sizeof(T)), "cudaMalloc", error)){
    return false;
  }
  ptr = static_cast<T *>(allocated);
  capacity = needed;
  return true;
}

template<typename T>
void freeDevicePtr(T * & ptr, std::size_t & capacity)
{
  if(ptr != nullptr){
    cudaFree(ptr);
    ptr = nullptr;
  }
  capacity = 0;
}

__host__ __device__ inline int floorMod(const int v, const int m)
{
  const int r = v % m;
  return r < 0 ? r + m : r;
}

__host__ __device__ inline std::size_t circularSlot(
  const int world_ix,
  const int world_iy,
  const int world_iz,
  const int wx,
  const int wy,
  const int wz)
{
  const std::size_t sx = static_cast<std::size_t>(floorMod(world_ix, wx));
  const std::size_t sy = static_cast<std::size_t>(floorMod(world_iy, wy));
  const std::size_t sz = static_cast<std::size_t>(floorMod(world_iz, wz));
  return (sx * static_cast<std::size_t>(wy) + sy) * static_cast<std::size_t>(wz) + sz;
}

struct GpuPose3f
{
  float tx;
  float ty;
  float tz;
  float r[9];
};

struct GpuOriginShift
{
  int prev_ox;
  int prev_oy;
  int prev_oz;
  int new_ox;
  int new_oy;
  int new_oz;
};

__global__ void clearAll3DKernel(
  const std::size_t n3,
  const float default_surface_z,
  float * log_odds,
  float * last_hit_t,
  float * last_seen_t,
  float * surface_z)
{
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= n3){
    return;
  }
  log_odds[idx] = 0.0f;
  last_hit_t[idx] = -1.0f;
  last_seen_t[idx] = -1.0f;
  surface_z[idx] = default_surface_z;
}

__global__ void slabClearKernel(
  const int wx,
  const int wy,
  const int wz,
  const GpuOriginShift shift,
  const float default_surface_z,
  float * log_odds,
  float * last_hit_t,
  float * last_seen_t,
  float * surface_z)
{
  const std::size_t n3 =
    static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy) *
    static_cast<std::size_t>(wz);
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= n3){
    return;
  }
  const int sz = static_cast<int>(idx % static_cast<std::size_t>(wz));
  const std::size_t col = idx / static_cast<std::size_t>(wz);
  const int sy = static_cast<int>(col % static_cast<std::size_t>(wy));
  const int sx = static_cast<int>(col / static_cast<std::size_t>(wy));

  const int old_ix = shift.prev_ox + floorMod(sx - floorMod(shift.prev_ox, wx), wx);
  const int old_iy = shift.prev_oy + floorMod(sy - floorMod(shift.prev_oy, wy), wy);
  const int old_iz = shift.prev_oz + floorMod(sz - floorMod(shift.prev_oz, wz), wz);

  if(old_ix < shift.new_ox || old_ix >= shift.new_ox + wx ||
     old_iy < shift.new_oy || old_iy >= shift.new_oy + wy ||
     old_iz < shift.new_oz || old_iz >= shift.new_oz + wz)
  {
    log_odds[idx] = 0.0f;
    last_hit_t[idx] = -1.0f;
    last_seen_t[idx] = -1.0f;
    surface_z[idx] = default_surface_z;
  }
}

__global__ void clearPolarGridKernel(
  const std::size_t n_polar,
  unsigned long long * polar_min_zr,
  unsigned int * polar_max_z_ord,
  unsigned int * polar_cnt,
  uint8_t * polar_is_ground)
{
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= n_polar){
    return;
  }
  polar_min_zr[idx] = kEmptyMinZR;
  polar_max_z_ord[idx] = 0u;
  polar_cnt[idx] = 0u;
  polar_is_ground[idx] = 0u;
}

__global__ void binPointsToPolarKernel(
  const MppiGpuPoint3f * points,
  const std::size_t point_count,
  const float sensor_x,
  const float sensor_y,
  const float sensor_z,
  const float max_range,
  const int num_sectors,
  const int num_bins,
  const float inv_bin_size,
  unsigned long long * polar_min_zr,
  unsigned int * polar_max_z_ord,
  unsigned int * polar_cnt)
{
  const std::size_t pid =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(pid >= point_count){
    return;
  }
  const MppiGpuPoint3f pt = points[pid];
  if(!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)){
    return;
  }
  const float dx = pt.x - sensor_x;
  const float dy = pt.y - sensor_y;
  const float dz = pt.z - sensor_z;
  const float r = hypotf(dx, dy);
  const float range3d = sqrtf(dx * dx + dy * dy + dz * dz);
  if(r < 0.05f || range3d > max_range){
    return;
  }

  float angle = atan2f(dy, dx);
  if(angle < 0.0f){
    angle += 2.0f * kPiF;
  }
  const float sector_scale = static_cast<float>(num_sectors) / (2.0f * kPiF);
  int s = static_cast<int>(floorf(angle * sector_scale));
  if(s < 0){
    s = 0;
  }
  else if(s >= num_sectors){
    s = s % num_sectors;
  }

  const int b = static_cast<int>(floorf(r * inv_bin_size));
  if(b < 0 || b >= num_bins){
    return;
  }

  const std::size_t idx =
    static_cast<std::size_t>(s) * static_cast<std::size_t>(num_bins) +
    static_cast<std::size_t>(b);
  const unsigned int z_ord = floatToOrderedUint(dz);
  const unsigned long long key =
    (static_cast<unsigned long long>(z_ord) << 32) |
    static_cast<unsigned long long>(__float_as_uint(r));
  atomicMin(&polar_min_zr[idx], key);
  atomicMax(&polar_max_z_ord[idx], z_ord);
  atomicAdd(&polar_cnt[idx], 1u);
}

__global__ void trackPolarGroundSectorsKernel(
  const int num_sectors,
  const int num_bins,
  const float bin_size,
  const float sensor_rel_x,
  const float sensor_rel_y,
  const float sensor_rel_z,
  const GpuPose3f base_pose_rel,
  const float base_contact_height,
  const float ground_seed_radius,
  const float ground_seed_z_tol,
  const float tan_max_slope,
  const float ground_slope_slack,
  const float max_step_height,
  const float max_ground_run_thickness,
  const unsigned long long * polar_min_zr,
  const unsigned int * polar_max_z_ord,
  const unsigned int * polar_cnt,
  float * polar_ground_z,
  uint8_t * polar_is_ground,
  uint8_t * sector_has_seed)
{
  const int s = static_cast<int>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(s >= num_sectors){
    return;
  }

  const float theta =
    (static_cast<float>(s) + 0.5f) * (2.0f * kPiF / static_cast<float>(num_sectors));
  const float ca = cosf(theta);
  const float sa = sinf(theta);

  // Robot contact plane in coordinates relative to sensor position.
  const float nx = base_pose_rel.r[2];
  const float ny = base_pose_rel.r[5];
  const float nz = base_pose_rel.r[8];
  const float safe_nz =
    (fabsf(nz) > 0.3f) ? nz : (nz >= 0.0f ? 0.3f : -0.3f);

  const float p0x = (base_pose_rel.tx - base_contact_height * nx) - sensor_rel_x;
  const float p0y = (base_pose_rel.ty - base_contact_height * ny) - sensor_rel_y;
  const float p0z = (base_pose_rel.tz - base_contact_height * nz) - sensor_rel_z;
  const float base_dx = base_pose_rel.tx - sensor_rel_x;
  const float base_dy = base_pose_rel.ty - sensor_rel_y;

  const float contact_slope_raw = -(nx * ca + ny * sa) / safe_nz;
  const float contact_slope =
    fminf(tan_max_slope, fmaxf(-tan_max_slope, contact_slope_raw));

  float last_r = 0.0f;
  float last_z = p0z + (nx * p0x + ny * p0y) / safe_nz;
  float last_slope = contact_slope;
  int last_b = -1;
  bool has_seed = false;

  const std::size_t base_offset =
    static_cast<std::size_t>(s) * static_cast<std::size_t>(num_bins);

  for(int b = 0; b < num_bins; ++b){
    const std::size_t idx = base_offset + static_cast<std::size_t>(b);
    if(polar_cnt[idx] == 0u){
      continue;
    }

    const unsigned long long key = polar_min_zr[idx];
    const float cur_z = orderedUintToFloat(static_cast<unsigned int>(key >> 32));
    const float cur_r = __uint_as_float(static_cast<unsigned int>(key & 0xffffffffull));
    const float max_z = orderedUintToFloat(polar_max_z_ord[idx]);
    const float span = max_z - cur_z;

    if(span > max_ground_run_thickness){
      continue;
    }

    const float dr = cur_r - last_r;
    if(dr < 0.01f){
      continue;
    }

    const float dr_eff = fmaxf(dr, 0.5f * bin_size);
    const float dz = cur_z - last_z;
    if(fabsf(dz) > dr_eff * tan_max_slope + ground_slope_slack){
      continue;
    }

    if(dr <= 0.30f && dz > max_step_height){
      continue;
    }

    const float px = cur_r * ca;
    const float py = cur_r * sa;
    const float base_dxy = hypotf(px - base_dx, py - base_dy);
    if(!has_seed && base_dxy <= ground_seed_radius){
      const float z_expected =
        p0z - (nx * (px - p0x) + ny * (py - p0y)) / safe_nz;
      if(fabsf(cur_z - z_expected) > ground_seed_z_tol){
        continue;
      }
    }

    const float seg_m = dz / fmaxf(dr, 1e-4f);
    for(int k = last_b + 1; k <= b; ++k){
      const float r_k = (static_cast<float>(k) + 0.5f) * bin_size;
      polar_ground_z[base_offset + static_cast<std::size_t>(k)] =
        last_z + seg_m * (r_k - last_r);
    }
    polar_is_ground[idx] = 1u;

    const float clamped_m = fminf(
      tan_max_slope, fmaxf(-tan_max_slope, dz / fmaxf(dr, bin_size)));
    if(has_seed){
      const float alpha = fminf(0.75f, fmaxf(0.25f, dr / (dr + 0.20f)));
      last_slope = (1.0f - alpha) * last_slope + alpha * clamped_m;
    }
    else if(dr > 0.5f){
      last_slope = 0.5f * last_slope + 0.5f * clamped_m;
    }

    last_r = cur_r;
    last_z = cur_z;
    last_b = b;
    has_seed = true;
  }

  for(int k = last_b + 1; k < num_bins; ++k){
    const float r_k = (static_cast<float>(k) + 0.5f) * bin_size;
    polar_ground_z[base_offset + static_cast<std::size_t>(k)] =
      last_z + last_slope * (r_k - last_r);
  }
  sector_has_seed[s] = has_seed ? 1u : 0u;
}

__global__ void smoothPolarGroundKernel(
  const int num_sectors,
  const int num_bins,
  const uint8_t * polar_is_ground,
  const uint8_t * sector_has_seed,
  const float * polar_ground_z,
  float * polar_ground_z_smooth)
{
  const std::size_t n_polar =
    static_cast<std::size_t>(num_sectors) * static_cast<std::size_t>(num_bins);
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= n_polar){
    return;
  }
  if(polar_is_ground[idx] != 0u){
    polar_ground_z_smooth[idx] = polar_ground_z[idx];
    return;
  }

  const int s = static_cast<int>(idx / static_cast<std::size_t>(num_bins));
  const int b = static_cast<int>(idx % static_cast<std::size_t>(num_bins));

  float w_sum = 0.0f;
  float z_sum = 0.0f;
  for(int ds = -1; ds <= 1; ++ds){
    int ns = s + ds;
    if(ns < 0){
      ns += num_sectors;
    }
    else if(ns >= num_sectors){
      ns -= num_sectors;
    }
    const std::size_t nidx =
      static_cast<std::size_t>(ns) * static_cast<std::size_t>(num_bins) +
      static_cast<std::size_t>(b);
    float w = 0.5f;
    if(polar_is_ground[nidx] != 0u){
      w = 4.0f;
    }
    else if(ds == 0 && sector_has_seed[s] != 0u){
      w = 2.0f;
    }
    else if(sector_has_seed[ns] != 0u){
      w = 1.5f;
    }
    w_sum += w;
    z_sum += w * polar_ground_z[nidx];
  }
  polar_ground_z_smooth[idx] = (w_sum > 0.0f) ? (z_sum / w_sum) : polar_ground_z[idx];
}

__global__ void classifyInputPointsKernel(
  const MppiGpuPoint3f * points,
  const std::size_t point_count,
  const double origin_world_x,
  const double origin_world_y,
  const double origin_world_z,
  const int wx,
  const int wy,
  const float inv_res,
  const float sensor_x,
  const float sensor_y,
  const float sensor_z,
  const float max_range,
  const int num_sectors,
  const int num_bins,
  const float inv_bin_size,
  const float obstacle_min_height,
  const float obstacle_max_height,
  const float * polar_ground_z_smooth,
  uint8_t * point_class,
  float * col_ground_z_sum,
  unsigned int * col_ground_cnt)
{
  const std::size_t pid =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(pid >= point_count){
    return;
  }

  const MppiGpuPoint3f pt = points[pid];
  if(!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)){
    point_class[pid] = kPointIgnore;
    return;
  }

  const float dx = pt.x - sensor_x;
  const float dy = pt.y - sensor_y;
  const float dz = pt.z - sensor_z;
  const float r = hypotf(dx, dy);
  const float range3d = sqrtf(dx * dx + dy * dy + dz * dz);
  if(range3d < 1e-4f || range3d > max_range){
    point_class[pid] = kPointIgnore;
    return;
  }

  float angle = atan2f(dy, dx);
  if(angle < 0.0f){
    angle += 2.0f * kPiF;
  }
  const float sector_scale = static_cast<float>(num_sectors) / (2.0f * kPiF);
  int s = static_cast<int>(floorf(angle * sector_scale));
  if(s < 0){
    s = 0;
  }
  else if(s >= num_sectors){
    s = s % num_sectors;
  }

  const float bf = r * inv_bin_size - 0.5f;
  int b0 = static_cast<int>(floorf(bf));
  if(b0 < 0){
    b0 = 0;
  }
  else if(b0 >= num_bins){
    b0 = num_bins - 1;
  }
  const int b1 = (b0 + 1 < num_bins) ? (b0 + 1) : (num_bins - 1);
  const float t = fminf(1.0f, fmaxf(0.0f, bf - static_cast<float>(b0)));

  const std::size_t s_off =
    static_cast<std::size_t>(s) * static_cast<std::size_t>(num_bins);
  const float gnd_z =
    (1.0f - t) * polar_ground_z_smooth[s_off + static_cast<std::size_t>(b0)] +
    t * polar_ground_z_smooth[s_off + static_cast<std::size_t>(b1)];
  const float h = dz - gnd_z;

  if(h >= obstacle_min_height && h <= obstacle_max_height){
    point_class[pid] = kPointObstacle;
  }
  else if(h > -0.35f && h < obstacle_min_height){
    point_class[pid] = kPointGround;
    const float ex = static_cast<float>(static_cast<double>(pt.x) - origin_world_x);
    const float ey = static_cast<float>(static_cast<double>(pt.y) - origin_world_y);
    const float ez = static_cast<float>(static_cast<double>(pt.z) - origin_world_z);
    const int lx = static_cast<int>(floorf(ex * inv_res));
    const int ly = static_cast<int>(floorf(ey * inv_res));
    if(lx >= 0 && lx < wx && ly >= 0 && ly < wy){
      const std::size_t col =
        static_cast<std::size_t>(ly) * static_cast<std::size_t>(wx) +
        static_cast<std::size_t>(lx);
      atomicAdd(&col_ground_z_sum[col], ez);
      atomicAdd(&col_ground_cnt[col], 1u);
    }
  }
  else{
    point_class[pid] = kPointIgnore;
  }
}

__global__ void finalizeGroundColumnsKernel(
  const std::size_t n2,
  const float * col_ground_z_sum,
  const unsigned int * col_ground_cnt,
  uint8_t * col_label,
  float * col_ground_z,
  unsigned int * counters)
{
  const std::size_t col =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(col >= n2){
    return;
  }
  const unsigned int cnt = col_ground_cnt[col];
  if(cnt > 0u){
    col_ground_z[col] = col_ground_z_sum[col] / static_cast<float>(cnt);
    col_label[col] = kLabelGround;
    atomicAdd(&counters[1], 1u);
  }
  else{
    col_ground_z[col] = 0.0f;
    col_label[col] = kLabelUnknown;
  }
}

__global__ void raycastKernel(
  const MppiGpuPoint3f * points,
  const uint8_t * point_class,
  const std::size_t point_count,
  const double origin_world_x,
  const double origin_world_y,
  const double origin_world_z,
  const int origin_ix,
  const int origin_iy,
  const int origin_iz,
  const int wx,
  const int wy,
  const int wz,
  const float res,
  const float inv_res,
  const float sensor_rel_x,
  const float sensor_rel_y,
  const float sensor_rel_z,
  const float base_rel_x,
  const float base_rel_y,
  const float max_range,
  const float clear_stop_margin,
  const float blind_zone_radius,
  const float miss_log_odds,
  float * frame_miss_lo,
  float * frame_z_sum,
  unsigned int * frame_hit_cnt)
{
  const std::size_t pid =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(pid >= point_count){
    return;
  }
  const MppiGpuPoint3f pt = points[pid];
  if(!isfinite(pt.x) || !isfinite(pt.y) || !isfinite(pt.z)){
    return;
  }

  const float ex = static_cast<float>(static_cast<double>(pt.x) - origin_world_x);
  const float ey = static_cast<float>(static_cast<double>(pt.y) - origin_world_y);
  const float ez = static_cast<float>(static_cast<double>(pt.z) - origin_world_z);

  const float dx = ex - sensor_rel_x;
  const float dy = ey - sensor_rel_y;
  const float dz = ez - sensor_rel_z;
  const float range = sqrtf(dx * dx + dy * dy + dz * dz);
  if(range < 1e-4f){
    return;
  }

  const bool is_obstacle = (point_class[pid] == kPointObstacle);
  const bool hit_in_range = is_obstacle && (range <= max_range);
  const int eix = static_cast<int>(floorf(ex * inv_res));
  const int eiy = static_cast<int>(floorf(ey * inv_res));
  const int eiz = static_cast<int>(floorf(ez * inv_res));

  if(hit_in_range &&
     eix >= 0 && eix < wx &&
     eiy >= 0 && eiy < wy &&
     eiz >= 0 && eiz < wz)
  {
    const std::size_t slot = circularSlot(
      origin_ix + eix, origin_iy + eiy, origin_iz + eiz, wx, wy, wz);
    const float local_z = fminf(fmaxf(ez - static_cast<float>(eiz) * res, 0.0f), res);
    atomicAdd(&frame_z_sum[slot], local_z);
    atomicAdd(&frame_hit_cnt[slot], 1u);
  }

  const float stop_dist = fminf(range - clear_stop_margin, max_range);
  if(stop_dist <= 0.0f){
    return;
  }

  const float inv_range = 1.0f / range;
  const float dir_x = dx * inv_range;
  const float dir_y = dy * inv_range;
  const float dir_z = dz * inv_range;

  int vx = static_cast<int>(floorf(sensor_rel_x * inv_res));
  int vy = static_cast<int>(floorf(sensor_rel_y * inv_res));
  int vz = static_cast<int>(floorf(sensor_rel_z * inv_res));

  const int step_x = dir_x > 0.0f ? 1 : (dir_x < 0.0f ? -1 : 0);
  const int step_y = dir_y > 0.0f ? 1 : (dir_y < 0.0f ? -1 : 0);
  const int step_z = dir_z > 0.0f ? 1 : (dir_z < 0.0f ? -1 : 0);

  const float t_delta_x = step_x != 0 ? (res / fabsf(dir_x)) : CUDART_INF_F;
  const float t_delta_y = step_y != 0 ? (res / fabsf(dir_y)) : CUDART_INF_F;
  const float t_delta_z = step_z != 0 ? (res / fabsf(dir_z)) : CUDART_INF_F;

  float t_max_x = CUDART_INF_F;
  if(step_x > 0){
    t_max_x = ((static_cast<float>(vx + 1) * res) - sensor_rel_x) / dir_x;
  }
  else if(step_x < 0){
    t_max_x = ((static_cast<float>(vx) * res) - sensor_rel_x) / dir_x;
  }

  float t_max_y = CUDART_INF_F;
  if(step_y > 0){
    t_max_y = ((static_cast<float>(vy + 1) * res) - sensor_rel_y) / dir_y;
  }
  else if(step_y < 0){
    t_max_y = ((static_cast<float>(vy) * res) - sensor_rel_y) / dir_y;
  }

  float t_max_z = CUDART_INF_F;
  if(step_z > 0){
    t_max_z = ((static_cast<float>(vz + 1) * res) - sensor_rel_z) / dir_z;
  }
  else if(step_z < 0){
    t_max_z = ((static_cast<float>(vz) * res) - sensor_rel_z) / dir_z;
  }

  const int max_steps = wx + wy + wz + 16;
  const float blind_sq = blind_zone_radius * blind_zone_radius;
  float t_curr = 0.0f;

  for(int step = 0; step < max_steps; ++step){
    if(t_curr > stop_dist){
      break;
    }
    if(vx >= 0 && vx < wx && vy >= 0 && vy < wy && vz >= 0 && vz < wz &&
       !(hit_in_range && vx == eix && vy == eiy && vz == eiz))
    {
      const float cx = (static_cast<float>(vx) + 0.5f) * res - base_rel_x;
      const float cy = (static_cast<float>(vy) + 0.5f) * res - base_rel_y;
      if(cx * cx + cy * cy >= blind_sq){
        const std::size_t slot = circularSlot(
          origin_ix + vx, origin_iy + vy, origin_iz + vz, wx, wy, wz);
        atomicAdd(&frame_miss_lo[slot], miss_log_odds);
      }
    }

    if(t_max_x <= t_max_y && t_max_x <= t_max_z){
      t_curr = t_max_x;
      t_max_x += t_delta_x;
      vx += step_x;
    }
    else if(t_max_y <= t_max_z){
      t_curr = t_max_y;
      t_max_y += t_delta_y;
      vy += step_y;
    }
    else{
      t_curr = t_max_z;
      t_max_z += t_delta_z;
      vz += step_z;
    }
  }
}

__global__ void integrateAndAgeKernel(
  const int origin_ix,
  const int origin_iy,
  const int origin_iz,
  const int wx,
  const int wy,
  const int wz,
  const float res,
  const float base_rel_x,
  const float base_rel_y,
  const float blind_zone_radius,
  const float visible_ttl,
  const float blind_ttl,
  const float hit_log_odds,
  const float miss_log_odds,
  const float min_log_odds,
  const float max_log_odds,
  const float occupied_threshold,
  const float rel_t,
  const float * frame_miss_lo,
  const float * frame_z_sum,
  const unsigned int * frame_hit_cnt,
  float * log_odds,
  float * last_hit_t,
  float * last_seen_t,
  float * surface_z,
  uint8_t * obs_cand_3d,
  unsigned int * counters)
{
  const std::size_t n3 =
    static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy) *
    static_cast<std::size_t>(wz);
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= n3){
    return;
  }

  float lo = log_odds[idx];
  const unsigned int hits = frame_hit_cnt[idx];
  const float miss_lo = frame_miss_lo[idx];

  if(hits > 0u){
    lo = fminf(max_log_odds, fmaxf(min_log_odds, lo + hit_log_odds));
    surface_z[idx] = fminf(fmaxf(frame_z_sum[idx] / static_cast<float>(hits), 0.0f), res);
    last_hit_t[idx] = rel_t;
    last_seen_t[idx] = rel_t;
  }
  else if(miss_lo < 0.0f){
    const float clamped_miss = fmaxf(miss_lo, miss_log_odds);
    lo = fminf(max_log_odds, fmaxf(min_log_odds, lo + clamped_miss));
    last_seen_t[idx] = rel_t;
  }

  const int sz = static_cast<int>(idx % static_cast<std::size_t>(wz));
  const std::size_t col = idx / static_cast<std::size_t>(wz);
  const int sy = static_cast<int>(col % static_cast<std::size_t>(wy));
  const int sx = static_cast<int>(col / static_cast<std::size_t>(wy));
  const int lx = floorMod(sx - floorMod(origin_ix, wx), wx);
  const int ly = floorMod(sy - floorMod(origin_iy, wy), wy);
  const int lz = floorMod(sz - floorMod(origin_iz, wz), wz);

  const float rx = (static_cast<float>(lx) + 0.5f) * res - base_rel_x;
  const float ry = (static_cast<float>(ly) + 0.5f) * res - base_rel_y;
  const float r_xy_sq = rx * rx + ry * ry;
  const float ttl = (r_xy_sq < blind_zone_radius * blind_zone_radius) ?
    blind_ttl : visible_ttl;

  const float hit_t = last_hit_t[idx];
  if(lo >= occupied_threshold && hit_t >= 0.0f && (rel_t - hit_t) > ttl){
    lo = 0.0f;
    last_hit_t[idx] = -1.0f;
  }

  log_odds[idx] = lo;
  const uint8_t occupied = (lo >= occupied_threshold) ? 1u : 0u;
  if(occupied != 0u){
    atomicAdd(&counters[0], 1u);
  }
  const std::size_t lidx =
    (static_cast<std::size_t>(ly) * static_cast<std::size_t>(wx) +
     static_cast<std::size_t>(lx)) * static_cast<std::size_t>(wz) +
    static_cast<std::size_t>(lz);
  obs_cand_3d[lidx] = occupied;
}

__global__ void clusterFilterObstaclesKernel(
  const int wx,
  const int wy,
  const int wz,
  const int min_neighbors,
  const uint8_t * obs_cand_3d,
  uint8_t * obs_final_3d,
  unsigned int * counters)
{
  const std::size_t n3 =
    static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy) *
    static_cast<std::size_t>(wz);
  const std::size_t lidx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(lidx >= n3){
    return;
  }
  if(obs_cand_3d[lidx] == 0u){
    obs_final_3d[lidx] = 0u;
    return;
  }
  if(min_neighbors <= 0){
    obs_final_3d[lidx] = 1u;
    atomicAdd(&counters[2], 1u);
    return;
  }

  const int lz = static_cast<int>(lidx % static_cast<std::size_t>(wz));
  const std::size_t col = lidx / static_cast<std::size_t>(wz);
  const int ly = static_cast<int>(col / static_cast<std::size_t>(wx));
  const int lx = static_cast<int>(col % static_cast<std::size_t>(wx));

  int neighbors = 0;
  for(int dx = -1; dx <= 1 && neighbors < min_neighbors; ++dx){
    const int nx = lx + dx;
    if(nx < 0 || nx >= wx){
      continue;
    }
    for(int dy = -1; dy <= 1 && neighbors < min_neighbors; ++dy){
      const int ny = ly + dy;
      if(ny < 0 || ny >= wy){
        continue;
      }
      for(int dz = -1; dz <= 1; ++dz){
        if(dx == 0 && dy == 0 && dz == 0){
          continue;
        }
        const int nz = lz + dz;
        if(nz < 0 || nz >= wz){
          continue;
        }
        const std::size_t nidx =
          (static_cast<std::size_t>(ny) * static_cast<std::size_t>(wx) +
           static_cast<std::size_t>(nx)) * static_cast<std::size_t>(wz) +
          static_cast<std::size_t>(nz);
        if(obs_cand_3d[nidx] != 0u){
          ++neighbors;
          if(neighbors >= min_neighbors){
            break;
          }
        }
      }
    }
  }

  if(neighbors >= min_neighbors){
    obs_final_3d[lidx] = 1u;
    atomicAdd(&counters[2], 1u);
  }
  else{
    obs_final_3d[lidx] = 0u;
  }
}

__global__ void projectObstaclesToPlanarKernel(
  const int origin_ix,
  const int origin_iy,
  const int origin_iz,
  const int wx,
  const int wy,
  const int wz,
  const float res,
  const GpuPose3f base_pose_rel,
  const float planar_min_z,
  const float planar_max_z,
  const float planar_origin_x,
  const float planar_origin_y,
  const float inv_planar_cell_size,
  const int planar_cells_x,
  const int planar_cells_y,
  const float * surface_z,
  const uint8_t * obs_final_3d,
  uint8_t * planar_occ)
{
  const std::size_t n3 =
    static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy) *
    static_cast<std::size_t>(wz);
  const std::size_t lidx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(lidx >= n3 || obs_final_3d[lidx] == 0u){
    return;
  }
  const int lz = static_cast<int>(lidx % static_cast<std::size_t>(wz));
  const std::size_t col = lidx / static_cast<std::size_t>(wz);
  const int ly = static_cast<int>(col / static_cast<std::size_t>(wx));
  const int lx = static_cast<int>(col % static_cast<std::size_t>(wx));

  const std::size_t slot = circularSlot(
    origin_ix + lx, origin_iy + ly, origin_iz + lz, wx, wy, wz);
  const float px = (static_cast<float>(lx) + 0.5f) * res - base_pose_rel.tx;
  const float py = (static_cast<float>(ly) + 0.5f) * res - base_pose_rel.ty;
  const float pz = static_cast<float>(lz) * res + surface_z[slot] - base_pose_rel.tz;

  // R^T * (p_world - base_pos)
  const float plane_x =
    base_pose_rel.r[0] * px + base_pose_rel.r[3] * py + base_pose_rel.r[6] * pz;
  const float plane_y =
    base_pose_rel.r[1] * px + base_pose_rel.r[4] * py + base_pose_rel.r[7] * pz;
  const float plane_z =
    base_pose_rel.r[2] * px + base_pose_rel.r[5] * py + base_pose_rel.r[8] * pz;

  if(plane_z < planar_min_z || plane_z > planar_max_z){
    return;
  }
  const int cx = static_cast<int>(floorf((plane_x - planar_origin_x) * inv_planar_cell_size));
  const int cy = static_cast<int>(floorf((plane_y - planar_origin_y) * inv_planar_cell_size));
  if(cx >= 0 && cx < planar_cells_x && cy >= 0 && cy < planar_cells_y){
    planar_occ[static_cast<std::size_t>(cy) * static_cast<std::size_t>(planar_cells_x) +
      static_cast<std::size_t>(cx)] = 1u;
  }
}

__global__ void scanBlocksKernel(
  const std::size_t np,
  const uint8_t * occ,
  std::uint32_t * offsets,
  std::uint32_t * block_sums)
{
  __shared__ std::uint32_t sdata[kScanBlockSize];
  const std::size_t tid = threadIdx.x;
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * kScanBlockSize + tid;
  const std::uint32_t val = (idx < np && occ[idx] != 0u) ? 1u : 0u;
  sdata[tid] = val;
  __syncthreads();

  for(unsigned int offset = 1u; offset < kScanBlockSize; offset <<= 1u){
    const std::uint32_t add_val = (tid >= offset) ? sdata[tid - offset] : 0u;
    __syncthreads();
    sdata[tid] += add_val;
    __syncthreads();
  }

  if(idx < np){
    offsets[idx] = sdata[tid] - val;
  }
  if(tid == kScanBlockSize - 1u){
    block_sums[blockIdx.x] = sdata[tid];
  }
}

__global__ void scanBlockSumsKernel(
  const std::size_t num_blocks,
  const std::size_t np,
  std::uint32_t * block_sums,
  std::uint32_t * total_out)
{
  // Single block up to 1024 threads handles up to 262,144 planar cells.
  extern __shared__ std::uint32_t ssums[];
  const std::size_t tid = threadIdx.x;
  const std::uint32_t val = (tid < num_blocks) ? block_sums[tid] : 0u;
  ssums[tid] = val;
  __syncthreads();

  for(unsigned int offset = 1u; offset < blockDim.x; offset <<= 1u){
    const std::uint32_t add_val = (tid >= offset) ? ssums[tid - offset] : 0u;
    __syncthreads();
    ssums[tid] += add_val;
    __syncthreads();
  }

  if(tid < num_blocks){
    block_sums[tid] = ssums[tid] - val;
  }
  if(tid == num_blocks - 1u){
    *total_out = ssums[tid];
  }
}

__global__ void addBlockSumsKernel(
  const std::size_t np,
  const std::uint32_t * block_sums,
  std::uint32_t * offsets)
{
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * kScanBlockSize + threadIdx.x;
  if(idx < np){
    offsets[idx] += block_sums[blockIdx.x];
  }
}

__global__ void scatterPlanarPointsKernel(
  const int px,
  const int py,
  const double origin_x,
  const double origin_y,
  const double cell_size,
  const uint8_t * occ,
  const std::uint32_t * offsets,
  double * points_xy)
{
  const std::size_t np = static_cast<std::size_t>(px) * static_cast<std::size_t>(py);
  const std::size_t idx =
    static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(idx >= np || occ[idx] == 0u){
    return;
  }
  const std::size_t out_idx = static_cast<std::size_t>(offsets[idx]);
  const int cy = static_cast<int>(idx / static_cast<std::size_t>(px));
  const int cx = static_cast<int>(idx % static_cast<std::size_t>(px));
  points_xy[2u * out_idx] =
    origin_x + (static_cast<double>(cx) + 0.5) * cell_size;
  points_xy[2u * out_idx + 1u] =
    origin_y + (static_cast<double>(cy) + 0.5) * cell_size;
}

__global__ void edtPassXKernel(
  const int px,
  const int py,
  const uint8_t * occ,
  float * edt_tmp,
  int * scratch_v,
  float * scratch_z)
{
  const int y = static_cast<int>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(y >= py){
    return;
  }
  int * v = scratch_v + static_cast<std::size_t>(y) * static_cast<std::size_t>(px);
  float * z = scratch_z + static_cast<std::size_t>(y) * static_cast<std::size_t>(px + 1);
  const uint8_t * row_occ = occ + static_cast<std::size_t>(y) * static_cast<std::size_t>(px);
  float * row_out = edt_tmp + static_cast<std::size_t>(y) * static_cast<std::size_t>(px);

  int k = 0;
  bool any_site = false;
  for(int q = 0; q < px; ++q){
    if(row_occ[q] == 0u){
      continue;
    }
    const float fq = static_cast<float>(q);
    float s = -CUDART_INF_F;
    while(any_site && k >= 0){
      const float fp = static_cast<float>(v[k]);
      s = (fq * fq - fp * fp) / (2.0f * (fq - fp));
      if(s > z[k]){
        break;
      }
      --k;
    }
    if(!any_site){
      any_site = true;
      k = 0;
      v[0] = q;
      z[0] = -CUDART_INF_F;
      z[1] = CUDART_INF_F;
    }
    else{
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = CUDART_INF_F;
    }
  }

  if(!any_site){
    for(int q = 0; q < px; ++q){
      row_out[q] = CUDART_INF_F;
    }
    return;
  }

  const int count = k + 1;
  int site = 0;
  for(int q = 0; q < px; ++q){
    const float fq = static_cast<float>(q);
    while(site + 1 < count && z[site + 1] < fq){
      ++site;
    }
    const float dx = fq - static_cast<float>(v[site]);
    row_out[q] = dx * dx;
  }
}

__global__ void edtPassYKernel(
  const int px,
  const int py,
  const float cell_size,
  const float * edt_tmp,
  float * edt_dist,
  int * scratch_v,
  float * scratch_z)
{
  const int x = static_cast<int>(blockIdx.x) * blockDim.x + threadIdx.x;
  if(x >= px){
    return;
  }
  int * v = scratch_v + static_cast<std::size_t>(x) * static_cast<std::size_t>(py);
  float * z = scratch_z + static_cast<std::size_t>(x) * static_cast<std::size_t>(py + 1);

  int k = 0;
  bool any_site = false;
  for(int q = 0; q < py; ++q){
    const float f_q = edt_tmp[static_cast<std::size_t>(q) * static_cast<std::size_t>(px) +
      static_cast<std::size_t>(x)];
    if(!isfinite(f_q)){
      continue;
    }
    const float fq = static_cast<float>(q);
    float s = -CUDART_INF_F;
    while(any_site && k >= 0){
      const int p = v[k];
      const float fp = static_cast<float>(p);
      const float f_p = edt_tmp[static_cast<std::size_t>(p) * static_cast<std::size_t>(px) +
        static_cast<std::size_t>(x)];
      s = ((f_q + fq * fq) - (f_p + fp * fp)) / (2.0f * (fq - fp));
      if(s > z[k]){
        break;
      }
      --k;
    }
    if(!any_site){
      any_site = true;
      k = 0;
      v[0] = q;
      z[0] = -CUDART_INF_F;
      z[1] = CUDART_INF_F;
    }
    else{
      ++k;
      v[k] = q;
      z[k] = s;
      z[k + 1] = CUDART_INF_F;
    }
  }

  if(!any_site){
    for(int q = 0; q < py; ++q){
      edt_dist[static_cast<std::size_t>(q) * static_cast<std::size_t>(px) +
        static_cast<std::size_t>(x)] = CUDART_INF_F;
    }
    return;
  }

  const int count = k + 1;
  int site = 0;
  for(int q = 0; q < py; ++q){
    const float fq = static_cast<float>(q);
    while(site + 1 < count && z[site + 1] < fq){
      ++site;
    }
    const int p = v[site];
    const float f_p = edt_tmp[static_cast<std::size_t>(p) * static_cast<std::size_t>(px) +
      static_cast<std::size_t>(x)];
    const float dy = fq - static_cast<float>(p);
    const float d2 = f_p + dy * dy;
    edt_dist[static_cast<std::size_t>(q) * static_cast<std::size_t>(px) +
      static_cast<std::size_t>(x)] = sqrtf(fmaxf(0.0f, d2)) * cell_size;
  }
}

bool validateConfig(const MppiGpuLocalGridConfig & cfg, std::string & error)
{
  if(!std::isfinite(cfg.voxel_size) || cfg.voxel_size <= 0.0){
    error = "voxel_size must be finite and positive";
    return false;
  }
  if(cfg.window_x <= 0 || cfg.window_y <= 0 || cfg.window_z <= 0){
    error = "window_x/window_y/window_z must be positive";
    return false;
  }
  if(!std::isfinite(cfg.max_range) || cfg.max_range <= 0.0){
    error = "max_range must be finite and positive";
    return false;
  }
  if(!std::isfinite(cfg.hit_log_odds) || cfg.hit_log_odds <= 0.0f ||
     !std::isfinite(cfg.miss_log_odds) || cfg.miss_log_odds >= 0.0f ||
     !std::isfinite(cfg.min_log_odds) || !std::isfinite(cfg.max_log_odds) ||
     cfg.min_log_odds >= cfg.max_log_odds ||
     !std::isfinite(cfg.occupied_threshold))
  {
    error = "invalid log-odds configuration";
    return false;
  }
  if(!std::isfinite(cfg.blind_zone_radius) || cfg.blind_zone_radius < 0.0 ||
     !std::isfinite(cfg.visible_ttl) || cfg.visible_ttl < 0.0 ||
     !std::isfinite(cfg.blind_ttl) || cfg.blind_ttl < 0.0 ||
     !std::isfinite(cfg.clear_stop_margin) || cfg.clear_stop_margin < 0.0)
  {
    error = "invalid ray-clearing or TTL configuration";
    return false;
  }
  if(!std::isfinite(cfg.max_ground_slope_deg) ||
     cfg.max_ground_slope_deg <= 0.0 || cfg.max_ground_slope_deg >= 85.0 ||
     !std::isfinite(cfg.max_step_height) || cfg.max_step_height <= 0.0 ||
     !std::isfinite(cfg.max_ground_run_thickness) || cfg.max_ground_run_thickness <= 0.0)
  {
    error = "invalid ground segmentation configuration";
    return false;
  }
  if(!std::isfinite(cfg.obstacle_min_height) || !std::isfinite(cfg.obstacle_max_height) ||
     cfg.obstacle_min_height > cfg.obstacle_max_height ||
     cfg.min_obstacle_neighbors < 0)
  {
    error = "invalid obstacle classification configuration";
    return false;
  }
  if(cfg.polar_num_sectors < 16 || cfg.polar_num_sectors > 1440 ||
     !std::isfinite(cfg.polar_bin_size) || cfg.polar_bin_size < 0.02)
  {
    error = "invalid polar scanline segmentation configuration";
    return false;
  }
  if(!std::isfinite(cfg.planar_min_z) || !std::isfinite(cfg.planar_max_z) ||
     cfg.planar_min_z > cfg.planar_max_z ||
     !std::isfinite(cfg.planar_cell_size) || cfg.planar_cell_size <= 0.0 ||
     cfg.planar_cells_x <= 0 || cfg.planar_cells_y <= 0)
  {
    error = "invalid planar projection configuration";
    return false;
  }
  const std::size_t np =
    static_cast<std::size_t>(cfg.planar_cells_x) *
    static_cast<std::size_t>(cfg.planar_cells_y);
  if(np > kScanBlockSize * 1024u){
    error = "planar cell count exceeds single-pass scan limit (262,144)";
    return false;
  }
  return true;
}

class MppiGpuLocalGridCuda final : public MppiGpuLocalGrid
{
public:
  MppiGpuLocalGridCuda()
  {
    int count = 0;
    const cudaError_t status = cudaGetDeviceCount(&count);
    if(status != cudaSuccess){
      cudaGetLastError();
      available_ = false;
      unavailable_reason_ = std::string("CUDA device query failed: ") +
        cudaGetErrorString(status);
      return;
    }
    if(count <= 0){
      available_ = false;
      unavailable_reason_ = "no CUDA-capable device detected";
      return;
    }
    available_ = true;
  }

  ~MppiGpuLocalGridCuda() override
  {
    releaseResources();
  }

  bool available(std::string * reason = nullptr) const override
  {
    if(!available_ && reason != nullptr){
      *reason = unavailable_reason_;
    }
    return available_;
  }

  bool configure(
    const MppiGpuLocalGridConfig & config,
    std::string & error) override
  {
    error.clear();
    if(!available(&error)){
      if(error.empty()){
        error = "CUDA device unavailable";
      }
      return false;
    }
    if(!validateConfig(config, error)){
      return false;
    }
    config_ = config;
    configured_ = false;
    has_valid_scene_ = false;

    if(stream_ == nullptr){
      if(!checkCuda(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking),
          "create CUDA stream", error))
      {
        return false;
      }
      for(auto & ev : events_){
        if(!checkCuda(cudaEventCreate(&ev), "create CUDA event", error)){
          releaseResources();
          return false;
        }
      }
    }

    const std::size_t n3 =
      static_cast<std::size_t>(config_.window_x) *
      static_cast<std::size_t>(config_.window_y) *
      static_cast<std::size_t>(config_.window_z);
    const std::size_t n2 =
      static_cast<std::size_t>(config_.window_x) *
      static_cast<std::size_t>(config_.window_y);
    const std::size_t np =
      static_cast<std::size_t>(config_.planar_cells_x) *
      static_cast<std::size_t>(config_.planar_cells_y);
    polar_num_sectors_ = config_.polar_num_sectors;
    polar_num_bins_ = std::max(
      1, static_cast<int>(std::ceil(config_.max_range / config_.polar_bin_size)));
    const std::size_t n_polar =
      static_cast<std::size_t>(polar_num_sectors_) *
      static_cast<std::size_t>(polar_num_bins_);
    const std::size_t num_scan_blocks =
      (np + kScanBlockSize - 1u) / kScanBlockSize;
    const std::size_t edt_v_needed = static_cast<std::size_t>(
      config_.planar_cells_x * config_.planar_cells_y);
    const std::size_t edt_z_needed = std::max(
      static_cast<std::size_t>(config_.planar_cells_y) *
        static_cast<std::size_t>(config_.planar_cells_x + 1),
      static_cast<std::size_t>(config_.planar_cells_x) *
        static_cast<std::size_t>(config_.planar_cells_y + 1));

    if(!ensureCapacity(d_log_odds_, cap_n3_, n3, error) ||
       !ensureCapacity(d_last_hit_t_, cap_last_hit_, n3, error) ||
       !ensureCapacity(d_last_seen_t_, cap_last_seen_, n3, error) ||
       !ensureCapacity(d_surface_z_, cap_surf_z_, n3, error) ||
       !ensureCapacity(d_frame_miss_lo_, cap_miss_, n3, error) ||
       !ensureCapacity(d_frame_z_sum_, cap_z_sum_, n3, error) ||
       !ensureCapacity(d_frame_hit_cnt_, cap_hit_cnt_, n3, error) ||
       !ensureCapacity(d_obs_cand_3d_, cap_obs_cand_, n3, error) ||
       !ensureCapacity(d_obs_final_3d_, cap_obs_final_, n3, error) ||
       !ensureCapacity(d_polar_min_zr_, cap_polar_min_zr_, n_polar, error) ||
       !ensureCapacity(d_polar_max_z_ord_, cap_polar_max_z_ord_, n_polar, error) ||
       !ensureCapacity(d_polar_cnt_, cap_polar_cnt_, n_polar, error) ||
       !ensureCapacity(d_polar_ground_z_, cap_polar_ground_z_, n_polar, error) ||
       !ensureCapacity(d_polar_ground_z_smooth_, cap_polar_ground_z_smooth_, n_polar, error) ||
       !ensureCapacity(d_polar_is_ground_, cap_polar_is_ground_, n_polar, error) ||
       !ensureCapacity(
         d_polar_sector_has_seed_, cap_polar_sector_has_seed_,
         static_cast<std::size_t>(polar_num_sectors_), error) ||
       !ensureCapacity(d_col_label_a_, cap_col_la_, n2, error) ||
       !ensureCapacity(d_col_ground_z_a_, cap_col_gza_, n2, error) ||
       !ensureCapacity(d_col_ground_z_sum_, cap_col_gzsum_, n2, error) ||
       !ensureCapacity(d_col_ground_cnt_, cap_col_gcnt_, n2, error) ||
       !ensureCapacity(d_planar_occ_, cap_planar_occ_, np, error) ||
       !ensureCapacity(d_planar_offsets_, cap_planar_off_, np + 1u, error) ||
       !ensureCapacity(d_scan_block_sums_, cap_scan_blk_, num_scan_blocks, error) ||
       !ensureCapacity(d_planar_points_xy_, cap_planar_pts_, 2u * np, error) ||
       !ensureCapacity(d_edt_tmp_, cap_edt_tmp_, np, error) ||
       !ensureCapacity(d_edt_dist_, cap_edt_dist_, np, error) ||
       !ensureCapacity(d_edt_v_, cap_edt_v_, edt_v_needed, error) ||
       !ensureCapacity(d_edt_z_, cap_edt_z_, edt_z_needed, error) ||
       !ensureCapacity(d_counters_, cap_counters_, 4u, error))
    {
      return false;
    }

    configured_ = true;
    return reset(error);
  }

  bool reset(std::string & error) override
  {
    error.clear();
    if(!configured_){
      error = "MppiGpuLocalGrid::reset called before configure()";
      return false;
    }
    const std::size_t n3 =
      static_cast<std::size_t>(config_.window_x) *
      static_cast<std::size_t>(config_.window_y) *
      static_cast<std::size_t>(config_.window_z);
    const unsigned int block = 256u;
    const unsigned int grid = static_cast<unsigned int>((n3 + block - 1u) / block);
    clearAll3DKernel<<<grid, block, 0, stream_>>>(
      n3, static_cast<float>(0.5 * config_.voxel_size),
      d_log_odds_, d_last_hit_t_, d_last_seen_t_, d_surface_z_);
    if(!checkCuda(cudaGetLastError(), "clearAll3DKernel launch", error) ||
       !checkCuda(cudaStreamSynchronize(stream_), "clearAll3DKernel sync", error))
    {
      return false;
    }
    has_origin_ = false;
    has_stamp_ = false;
    has_valid_scene_ = false;
    stats_ = MppiGpuLocalGridStats{};
    return true;
  }

  bool update(
    const std::vector<MppiGpuPoint3f> & map_points,
    const MppiGpuPoint3f & sensor_origin_map,
    const MppiGpuPose3d & base_pose_map,
    double stamp_sec,
    std::string & error) override
  {
    error.clear();
    if(!configured_){
      error = "MppiGpuLocalGrid::update called before configure()";
      return false;
    }
    if(!std::isfinite(stamp_sec) ||
       !std::isfinite(sensor_origin_map.x) ||
       !std::isfinite(sensor_origin_map.y) ||
       !std::isfinite(sensor_origin_map.z))
    {
      error = "non-finite stamp or sensor origin";
      return false;
    }
    for(int i = 0; i < 3; ++i){
      if(!std::isfinite(base_pose_map.translation[i])){
        error = "non-finite base translation";
        return false;
      }
    }
    for(int i = 0; i < 9; ++i){
      if(!std::isfinite(base_pose_map.rotation[i])){
        error = "non-finite base rotation";
        return false;
      }
    }

    if(has_stamp_ && stamp_sec < last_stamp_sec_){
      if(!reset(error)){
        return false;
      }
    }
    if(!has_stamp_){
      t0_sec_ = stamp_sec;
      has_stamp_ = true;
    }
    last_stamp_sec_ = stamp_sec;
    const float rel_t = static_cast<float>(stamp_sec - t0_sec_);

    const auto wall_start = std::chrono::steady_clock::now();
    has_valid_scene_ = false;

    const int wx = config_.window_x;
    const int wy = config_.window_y;
    const int wz = config_.window_z;
    const double res_d = config_.voxel_size;
    const float res = static_cast<float>(res_d);
    const float inv_res = 1.0f / res;
    const std::size_t n3 =
      static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy) *
      static_cast<std::size_t>(wz);
    const std::size_t n2 =
      static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy);
    const std::size_t np =
      static_cast<std::size_t>(config_.planar_cells_x) *
      static_cast<std::size_t>(config_.planar_cells_y);

    const int new_ox =
      static_cast<int>(std::floor(base_pose_map.translation[0] / res_d)) - wx / 2;
    const int new_oy =
      static_cast<int>(std::floor(base_pose_map.translation[1] / res_d)) - wy / 2;
    const int new_oz =
      static_cast<int>(std::floor(base_pose_map.translation[2] / res_d)) - wz / 2;

    if(!ensureCapacity(d_input_points_, cap_input_pts_, map_points.size(), error) ||
       !ensureCapacity(d_point_class_, cap_point_class_, map_points.size(), error))
    {
      return false;
    }

    if(!checkCuda(cudaEventRecord(events_[0], stream_), "record event 0", error)){
      return false;
    }
    if(!map_points.empty()){
      if(!checkCuda(cudaMemcpyAsync(
          d_input_points_, map_points.data(),
          map_points.size() * sizeof(MppiGpuPoint3f),
          cudaMemcpyHostToDevice, stream_), "upload map points", error))
      {
        return false;
      }
    }
    if(!checkCuda(cudaEventRecord(events_[1], stream_), "record event 1", error)){
      return false;
    }

    const unsigned int block = 256u;
    const unsigned int grid3 = static_cast<unsigned int>((n3 + block - 1u) / block);
    const unsigned int grid2 = static_cast<unsigned int>((n2 + block - 1u) / block);

    if(!has_origin_ ||
       std::abs(new_ox - origin_ix_) >= wx ||
       std::abs(new_oy - origin_iy_) >= wy ||
       std::abs(new_oz - origin_iz_) >= wz)
    {
      clearAll3DKernel<<<grid3, block, 0, stream_>>>(
        n3, 0.5f * res, d_log_odds_, d_last_hit_t_, d_last_seen_t_, d_surface_z_);
      if(!checkCuda(cudaGetLastError(), "clearAll3DKernel launch", error)){
        return false;
      }
    }
    else if(new_ox != origin_ix_ || new_oy != origin_iy_ || new_oz != origin_iz_){
      const GpuOriginShift shift{
        origin_ix_, origin_iy_, origin_iz_, new_ox, new_oy, new_oz};
      slabClearKernel<<<grid3, block, 0, stream_>>>(
        wx, wy, wz, shift, 0.5f * res,
        d_log_odds_, d_last_hit_t_, d_last_seen_t_, d_surface_z_);
      if(!checkCuda(cudaGetLastError(), "slabClearKernel launch", error)){
        return false;
      }
    }
    origin_ix_ = new_ox;
    origin_iy_ = new_oy;
    origin_iz_ = new_oz;
    has_origin_ = true;

    const double origin_world_x = static_cast<double>(origin_ix_) * res_d;
    const double origin_world_y = static_cast<double>(origin_iy_) * res_d;
    const double origin_world_z = static_cast<double>(origin_iz_) * res_d;

    const float sensor_rel_x =
      static_cast<float>(static_cast<double>(sensor_origin_map.x) - origin_world_x);
    const float sensor_rel_y =
      static_cast<float>(static_cast<double>(sensor_origin_map.y) - origin_world_y);
    const float sensor_rel_z =
      static_cast<float>(static_cast<double>(sensor_origin_map.z) - origin_world_z);

    GpuPose3f base_rel;
    base_rel.tx = static_cast<float>(base_pose_map.translation[0] - origin_world_x);
    base_rel.ty = static_cast<float>(base_pose_map.translation[1] - origin_world_y);
    base_rel.tz = static_cast<float>(base_pose_map.translation[2] - origin_world_z);
    for(int i = 0; i < 9; ++i){
      base_rel.r[i] = static_cast<float>(base_pose_map.rotation[i]);
    }
    last_base_rel_ = base_rel;

    if(!checkCuda(cudaMemsetAsync(d_frame_miss_lo_, 0, n3 * sizeof(float), stream_),
        "clear frame_miss_lo", error) ||
       !checkCuda(cudaMemsetAsync(d_frame_z_sum_, 0, n3 * sizeof(float), stream_),
        "clear frame_z_sum", error) ||
       !checkCuda(cudaMemsetAsync(d_frame_hit_cnt_, 0, n3 * sizeof(unsigned int), stream_),
        "clear frame_hit_cnt", error) ||
       !checkCuda(cudaMemsetAsync(d_col_label_a_, 0, n2 * sizeof(uint8_t), stream_),
        "clear col_label", error) ||
       !checkCuda(cudaMemsetAsync(d_col_ground_z_a_, 0, n2 * sizeof(float), stream_),
        "clear col_ground_z", error) ||
       !checkCuda(cudaMemsetAsync(d_col_ground_z_sum_, 0, n2 * sizeof(float), stream_),
        "clear col_ground_z_sum", error) ||
       !checkCuda(cudaMemsetAsync(d_col_ground_cnt_, 0, n2 * sizeof(unsigned int), stream_),
        "clear col_ground_cnt", error) ||
       !checkCuda(cudaMemsetAsync(d_counters_, 0, 4u * sizeof(unsigned int), stream_),
        "clear counters", error))
    {
      return false;
    }

    // Kernel 1: Single-frame GPU polar scanline ground segmentation.
    const std::size_t n_polar =
      static_cast<std::size_t>(polar_num_sectors_) *
      static_cast<std::size_t>(polar_num_bins_);
    const unsigned int grid_polar =
      static_cast<unsigned int>((n_polar + block - 1u) / block);
    const unsigned int grid_sectors =
      static_cast<unsigned int>((polar_num_sectors_ + block - 1u) / block);
    const float polar_bin_size = static_cast<float>(config_.polar_bin_size);
    const float inv_polar_bin_size = 1.0f / polar_bin_size;
    const float tan_max_slope = static_cast<float>(
      std::tan(config_.max_ground_slope_deg * kPi / 180.0));

    clearPolarGridKernel<<<grid_polar, block, 0, stream_>>>(
      n_polar, d_polar_min_zr_, d_polar_max_z_ord_, d_polar_cnt_, d_polar_is_ground_);
    if(!checkCuda(cudaGetLastError(), "clearPolarGridKernel launch", error)){
      return false;
    }

    if(!map_points.empty()){
      const unsigned int grid_pts =
        static_cast<unsigned int>((map_points.size() + block - 1u) / block);
      binPointsToPolarKernel<<<grid_pts, block, 0, stream_>>>(
        d_input_points_, map_points.size(),
        sensor_origin_map.x, sensor_origin_map.y, sensor_origin_map.z,
        static_cast<float>(config_.max_range),
        polar_num_sectors_, polar_num_bins_, inv_polar_bin_size,
        d_polar_min_zr_, d_polar_max_z_ord_, d_polar_cnt_);
      if(!checkCuda(cudaGetLastError(), "binPointsToPolarKernel launch", error)){
        return false;
      }
    }

    trackPolarGroundSectorsKernel<<<grid_sectors, block, 0, stream_>>>(
      polar_num_sectors_, polar_num_bins_, polar_bin_size,
      sensor_rel_x, sensor_rel_y, sensor_rel_z,
      base_rel,
      static_cast<float>(config_.base_contact_height),
      static_cast<float>(config_.ground_seed_radius),
      static_cast<float>(config_.ground_seed_z_tolerance),
      tan_max_slope,
      static_cast<float>(config_.ground_slope_slack),
      static_cast<float>(config_.max_step_height),
      static_cast<float>(config_.max_ground_run_thickness),
      d_polar_min_zr_, d_polar_max_z_ord_, d_polar_cnt_,
      d_polar_ground_z_, d_polar_is_ground_, d_polar_sector_has_seed_);
    if(!checkCuda(cudaGetLastError(), "trackPolarGroundSectorsKernel launch", error)){
      return false;
    }

    smoothPolarGroundKernel<<<grid_polar, block, 0, stream_>>>(
      polar_num_sectors_, polar_num_bins_,
      d_polar_is_ground_, d_polar_sector_has_seed_,
      d_polar_ground_z_, d_polar_ground_z_smooth_);
    if(!checkCuda(cudaGetLastError(), "smoothPolarGroundKernel launch", error)){
      return false;
    }

    if(!map_points.empty()){
      const unsigned int grid_pts =
        static_cast<unsigned int>((map_points.size() + block - 1u) / block);
      classifyInputPointsKernel<<<grid_pts, block, 0, stream_>>>(
        d_input_points_, map_points.size(),
        origin_world_x, origin_world_y, origin_world_z,
        wx, wy, inv_res,
        sensor_origin_map.x, sensor_origin_map.y, sensor_origin_map.z,
        static_cast<float>(config_.max_range),
        polar_num_sectors_, polar_num_bins_, inv_polar_bin_size,
        static_cast<float>(config_.obstacle_min_height),
        static_cast<float>(config_.obstacle_max_height),
        d_polar_ground_z_smooth_,
        d_point_class_, d_col_ground_z_sum_, d_col_ground_cnt_);
      if(!checkCuda(cudaGetLastError(), "classifyInputPointsKernel launch", error)){
        return false;
      }
    }

    finalizeGroundColumnsKernel<<<grid2, block, 0, stream_>>>(
      n2, d_col_ground_z_sum_, d_col_ground_cnt_,
      d_col_label_a_, d_col_ground_z_a_, d_counters_);
    if(!checkCuda(cudaGetLastError(), "finalizeGroundColumnsKernel launch", error) ||
       !checkCuda(cudaEventRecord(events_[2], stream_), "record event 2", error))
    {
      return false;
    }

    active_col_label_ = d_col_label_a_;
    active_col_ground_z_ = d_col_ground_z_a_;

    // Kernel 2: 3D rolling obstacle memory (mark obstacle hits only, clear with all rays) + cluster filter.
    if(!map_points.empty()){
      const unsigned int grid_pts =
        static_cast<unsigned int>((map_points.size() + block - 1u) / block);
      raycastKernel<<<grid_pts, block, 0, stream_>>>(
        d_input_points_, d_point_class_, map_points.size(),
        origin_world_x, origin_world_y, origin_world_z,
        origin_ix_, origin_iy_, origin_iz_,
        wx, wy, wz, res, inv_res,
        sensor_rel_x, sensor_rel_y, sensor_rel_z,
        base_rel.tx, base_rel.ty,
        static_cast<float>(config_.max_range),
        static_cast<float>(config_.clear_stop_margin),
        static_cast<float>(config_.blind_zone_radius),
        config_.miss_log_odds,
        d_frame_miss_lo_, d_frame_z_sum_, d_frame_hit_cnt_);
      if(!checkCuda(cudaGetLastError(), "raycastKernel launch", error)){
        return false;
      }
    }

    integrateAndAgeKernel<<<grid3, block, 0, stream_>>>(
      origin_ix_, origin_iy_, origin_iz_,
      wx, wy, wz, res,
      base_rel.tx, base_rel.ty,
      static_cast<float>(config_.blind_zone_radius),
      static_cast<float>(config_.visible_ttl),
      static_cast<float>(config_.blind_ttl),
      config_.hit_log_odds,
      config_.miss_log_odds,
      config_.min_log_odds,
      config_.max_log_odds,
      config_.occupied_threshold,
      rel_t,
      d_frame_miss_lo_, d_frame_z_sum_, d_frame_hit_cnt_,
      d_log_odds_, d_last_hit_t_, d_last_seen_t_, d_surface_z_,
      d_obs_cand_3d_, d_counters_);
    if(!checkCuda(cudaGetLastError(), "integrateAndAgeKernel launch", error)){
      return false;
    }

    clusterFilterObstaclesKernel<<<grid3, block, 0, stream_>>>(
      wx, wy, wz, config_.min_obstacle_neighbors,
      d_obs_cand_3d_, d_obs_final_3d_, d_counters_);
    if(!checkCuda(cudaGetLastError(), "clusterFilterObstaclesKernel launch", error) ||
       !checkCuda(cudaEventRecord(events_[3], stream_), "record event 3", error))
    {
      return false;
    }

    // Kernel 3: Frozen base_link planar projection + prefix sum + parabolic EDT.
    const int px = config_.planar_cells_x;
    const int py = config_.planar_cells_y;
    const double planar_cell_size = config_.planar_cell_size;
    const double planar_origin_x = -0.5 * static_cast<double>(px) * planar_cell_size;
    const double planar_origin_y = -0.5 * static_cast<double>(py) * planar_cell_size;

    if(!checkCuda(cudaMemsetAsync(d_planar_occ_, 0, np * sizeof(uint8_t), stream_),
        "clear planar_occ", error))
    {
      return false;
    }

    projectObstaclesToPlanarKernel<<<grid3, block, 0, stream_>>>(
      origin_ix_, origin_iy_, origin_iz_,
      wx, wy, wz, res,
      base_rel,
      static_cast<float>(config_.planar_min_z),
      static_cast<float>(config_.planar_max_z),
      static_cast<float>(planar_origin_x),
      static_cast<float>(planar_origin_y),
      static_cast<float>(1.0 / planar_cell_size),
      px, py,
      d_surface_z_, d_obs_final_3d_, d_planar_occ_);
    if(!checkCuda(cudaGetLastError(), "projectObstaclesToPlanarKernel launch", error)){
      return false;
    }

    const unsigned int scan_grid =
      static_cast<unsigned int>((np + kScanBlockSize - 1u) / kScanBlockSize);
    scanBlocksKernel<<<scan_grid, kScanBlockSize, 0, stream_>>>(
      np, d_planar_occ_, d_planar_offsets_, d_scan_block_sums_);
    if(!checkCuda(cudaGetLastError(), "scanBlocksKernel launch", error)){
      return false;
    }

    unsigned int blk_scan_threads = 1u;
    while(blk_scan_threads < scan_grid){
      blk_scan_threads <<= 1u;
    }
    scanBlockSumsKernel<<<1u, blk_scan_threads,
      blk_scan_threads * sizeof(std::uint32_t), stream_>>>(
      scan_grid, np, d_scan_block_sums_, d_planar_offsets_ + np);
    if(!checkCuda(cudaGetLastError(), "scanBlockSumsKernel launch", error)){
      return false;
    }

    addBlockSumsKernel<<<scan_grid, kScanBlockSize, 0, stream_>>>(
      np, d_scan_block_sums_, d_planar_offsets_);
    if(!checkCuda(cudaGetLastError(), "addBlockSumsKernel launch", error)){
      return false;
    }

    scatterPlanarPointsKernel<<<scan_grid, kScanBlockSize, 0, stream_>>>(
      px, py, planar_origin_x, planar_origin_y, planar_cell_size,
      d_planar_occ_, d_planar_offsets_, d_planar_points_xy_);
    if(!checkCuda(cudaGetLastError(), "scatterPlanarPointsKernel launch", error)){
      return false;
    }

    const unsigned int edt_block = 64u;
    const unsigned int edt_grid_x =
      static_cast<unsigned int>((py + edt_block - 1) / edt_block);
    const unsigned int edt_grid_y =
      static_cast<unsigned int>((px + edt_block - 1) / edt_block);

    edtPassXKernel<<<edt_grid_x, edt_block, 0, stream_>>>(
      px, py, d_planar_occ_, d_edt_tmp_, d_edt_v_, d_edt_z_);
    if(!checkCuda(cudaGetLastError(), "edtPassXKernel launch", error)){
      return false;
    }

    edtPassYKernel<<<edt_grid_y, edt_block, 0, stream_>>>(
      px, py, static_cast<float>(planar_cell_size),
      d_edt_tmp_, d_edt_dist_, d_edt_v_, d_edt_z_);
    if(!checkCuda(cudaGetLastError(), "edtPassYKernel launch", error) ||
       !checkCuda(cudaEventRecord(events_[4], stream_), "record event 4", error))
    {
      return false;
    }

    unsigned int host_counters[4]{0, 0, 0, 0};
    std::uint32_t host_planar_pts = 0;
    if(!checkCuda(cudaMemcpyAsync(
        host_counters, d_counters_, 4u * sizeof(unsigned int),
        cudaMemcpyDeviceToHost, stream_), "readback counters", error) ||
       !checkCuda(cudaMemcpyAsync(
        &host_planar_pts, d_planar_offsets_ + np, sizeof(std::uint32_t),
        cudaMemcpyDeviceToHost, stream_), "readback planar point count", error) ||
       !checkCuda(cudaStreamSynchronize(stream_), "update stream sync", error))
    {
      return false;
    }

    float upload_ms = 0.0f;
    float raycast_ms = 0.0f;
    float ground_ms = 0.0f;
    float planar_edt_ms = 0.0f;
    cudaEventElapsedTime(&upload_ms, events_[0], events_[1]);
    cudaEventElapsedTime(&ground_ms, events_[1], events_[2]);
    cudaEventElapsedTime(&raycast_ms, events_[2], events_[3]);
    cudaEventElapsedTime(&planar_edt_ms, events_[3], events_[4]);

    stats_.upload_ms = static_cast<double>(upload_ms);
    stats_.raycast_ms = static_cast<double>(raycast_ms);
    stats_.ground_ms = static_cast<double>(ground_ms);
    stats_.planar_edt_ms = static_cast<double>(planar_edt_ms);
    stats_.total_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - wall_start).count();
    stats_.input_points = map_points.size();
    stats_.active_occupied_voxels = host_counters[0];
    stats_.ground_cells = host_counters[1];
    stats_.obstacle_voxels = host_counters[2];
    stats_.planar_obstacle_points = host_planar_pts;

    device_view_ = MppiPlanarObstacleGridView{};
    device_view_.cell_offsets = d_planar_offsets_;
    device_view_.points_xy = d_planar_points_xy_;
    device_view_.cells_x = static_cast<std::size_t>(px);
    device_view_.cells_y = static_cast<std::size_t>(py);
    device_view_.point_count = static_cast<std::size_t>(host_planar_pts);
    device_view_.cell_size = planar_cell_size;
    device_view_.origin_x = planar_origin_x;
    device_view_.origin_y = planar_origin_y;
    device_view_.valid = true;
    device_view_.distance_field = MppiPlanarDistanceFieldView{
      d_edt_dist_,
      static_cast<std::size_t>(px),
      static_cast<std::size_t>(py),
      planar_origin_x,
      planar_origin_y,
      planar_cell_size};

    has_valid_scene_ = true;
    return true;
  }

  MppiPlanarObstacleGridView devicePlanarView() const override
  {
    return has_valid_scene_ ? device_view_ : MppiPlanarObstacleGridView{};
  }

  bool downloadPlanarGrid(
    MppiPlanarObstacleGrid & grid,
    std::string & error,
    bool include_distance_field) const override
  {
    error.clear();
    grid = MppiPlanarObstacleGrid{};
    if(!has_valid_scene_){
      error = "downloadPlanarGrid called before a valid update()";
      return false;
    }
    const std::size_t np =
      device_view_.cells_x * device_view_.cells_y;
    grid.cells_x = device_view_.cells_x;
    grid.cells_y = device_view_.cells_y;
    grid.point_count = device_view_.point_count;
    grid.cell_size = device_view_.cell_size;
    grid.origin_x = device_view_.origin_x;
    grid.origin_y = device_view_.origin_y;

    grid.cell_offsets.resize(np + 1u);
    grid.points_xy.resize(2u * device_view_.point_count);
    grid.distance_field.width = device_view_.cells_x;
    grid.distance_field.height = device_view_.cells_y;
    grid.distance_field.origin_x = device_view_.origin_x;
    grid.distance_field.origin_y = device_view_.origin_y;
    grid.distance_field.resolution = device_view_.cell_size;
    if(include_distance_field){
      grid.distance_field.distances.resize(np);
    }

    if(!checkCuda(cudaMemcpy(
        grid.cell_offsets.data(), d_planar_offsets_,
        (np + 1u) * sizeof(std::uint32_t), cudaMemcpyDeviceToHost),
        "copy planar offsets to host", error) ||
       (device_view_.point_count > 0 && !checkCuda(cudaMemcpy(
        grid.points_xy.data(), d_planar_points_xy_,
        2u * device_view_.point_count * sizeof(double), cudaMemcpyDeviceToHost),
        "copy planar points to host", error)) ||
       (include_distance_field && !checkCuda(cudaMemcpy(
        grid.distance_field.distances.data(), d_edt_dist_,
        np * sizeof(float), cudaMemcpyDeviceToHost),
        "copy planar distance field to host", error)))
    {
      grid = MppiPlanarObstacleGrid{};
      return false;
    }

    grid.valid = true;
    return true;
  }

  bool downloadDebugClouds(
    std::vector<MppiGpuPoint3f> & ground_points,
    std::vector<MppiGpuPoint3f> & obstacle_points,
    std::string & error) const override
  {
    error.clear();
    ground_points.clear();
    obstacle_points.clear();
    if(!has_valid_scene_){
      error = "downloadDebugClouds called before a valid update()";
      return false;
    }
    const int wx = config_.window_x;
    const int wy = config_.window_y;
    const int wz = config_.window_z;
    const std::size_t n2 =
      static_cast<std::size_t>(wx) * static_cast<std::size_t>(wy);
    const std::size_t n3 = n2 * static_cast<std::size_t>(wz);

    std::vector<uint8_t> host_labels(n2);
    std::vector<float> host_ground_z(n2);
    std::vector<uint8_t> host_obs(n3);
    std::vector<float> host_surf_z(n3);

    if(!checkCuda(cudaMemcpy(host_labels.data(), active_col_label_,
        n2 * sizeof(uint8_t), cudaMemcpyDeviceToHost),
        "copy col labels to host", error) ||
       !checkCuda(cudaMemcpy(host_ground_z.data(), active_col_ground_z_,
        n2 * sizeof(float), cudaMemcpyDeviceToHost),
        "copy ground z to host", error) ||
       !checkCuda(cudaMemcpy(host_obs.data(), d_obs_final_3d_,
        n3 * sizeof(uint8_t), cudaMemcpyDeviceToHost),
        "copy final obstacles to host", error) ||
       !checkCuda(cudaMemcpy(host_surf_z.data(), d_surface_z_,
        n3 * sizeof(float), cudaMemcpyDeviceToHost),
        "copy surface z to host", error))
    {
      return false;
    }

    const double res = config_.voxel_size;
    const double ox_w = static_cast<double>(origin_ix_) * res;
    const double oy_w = static_cast<double>(origin_iy_) * res;
    const double oz_w = static_cast<double>(origin_iz_) * res;

    for(int ly = 0; ly < wy; ++ly){
      for(int lx = 0; lx < wx; ++lx){
        const std::size_t col =
          static_cast<std::size_t>(ly) * static_cast<std::size_t>(wx) +
          static_cast<std::size_t>(lx);
        if(host_labels[col] == kLabelGround){
          ground_points.push_back(MppiGpuPoint3f{
            static_cast<float>(ox_w + (static_cast<double>(lx) + 0.5) * res),
            static_cast<float>(oy_w + (static_cast<double>(ly) + 0.5) * res),
            static_cast<float>(oz_w + static_cast<double>(host_ground_z[col]))});
        }
        for(int lz = 0; lz < wz; ++lz){
          const std::size_t lidx =
            col * static_cast<std::size_t>(wz) + static_cast<std::size_t>(lz);
          if(host_obs[lidx] != 0u){
            const std::size_t slot = circularSlot(
              origin_ix_ + lx, origin_iy_ + ly, origin_iz_ + lz, wx, wy, wz);
            const float px = (static_cast<float>(lx) + 0.5f) * static_cast<float>(res) -
              last_base_rel_.tx;
            const float py = (static_cast<float>(ly) + 0.5f) * static_cast<float>(res) -
              last_base_rel_.ty;
            const float pz = static_cast<float>(lz) * static_cast<float>(res) +
              host_surf_z[slot] - last_base_rel_.tz;
            const float plane_z =
              last_base_rel_.r[2] * px + last_base_rel_.r[5] * py + last_base_rel_.r[8] * pz;
            if(plane_z < static_cast<float>(config_.planar_min_z) ||
               plane_z > static_cast<float>(config_.planar_max_z))
            {
              continue;
            }
            obstacle_points.push_back(MppiGpuPoint3f{
              static_cast<float>(ox_w + (static_cast<double>(lx) + 0.5) * res),
              static_cast<float>(oy_w + (static_cast<double>(ly) + 0.5) * res),
              static_cast<float>(oz_w + static_cast<double>(lz) * res +
                static_cast<double>(host_surf_z[slot]))});
          }
        }
      }
    }
    return true;
  }

  MppiGpuLocalGridStats lastStats() const override
  {
    return stats_;
  }

private:
  void releaseResources()
  {
    freeDevicePtr(d_log_odds_, cap_n3_);
    freeDevicePtr(d_last_hit_t_, cap_last_hit_);
    freeDevicePtr(d_last_seen_t_, cap_last_seen_);
    freeDevicePtr(d_surface_z_, cap_surf_z_);
    freeDevicePtr(d_frame_miss_lo_, cap_miss_);
    freeDevicePtr(d_frame_z_sum_, cap_z_sum_);
    freeDevicePtr(d_frame_hit_cnt_, cap_hit_cnt_);
    freeDevicePtr(d_obs_cand_3d_, cap_obs_cand_);
    freeDevicePtr(d_obs_final_3d_, cap_obs_final_);
    freeDevicePtr(d_polar_min_zr_, cap_polar_min_zr_);
    freeDevicePtr(d_polar_max_z_ord_, cap_polar_max_z_ord_);
    freeDevicePtr(d_polar_cnt_, cap_polar_cnt_);
    freeDevicePtr(d_polar_ground_z_, cap_polar_ground_z_);
    freeDevicePtr(d_polar_ground_z_smooth_, cap_polar_ground_z_smooth_);
    freeDevicePtr(d_polar_is_ground_, cap_polar_is_ground_);
    freeDevicePtr(d_polar_sector_has_seed_, cap_polar_sector_has_seed_);
    freeDevicePtr(d_col_label_a_, cap_col_la_);
    freeDevicePtr(d_col_ground_z_a_, cap_col_gza_);
    freeDevicePtr(d_col_ground_z_sum_, cap_col_gzsum_);
    freeDevicePtr(d_col_ground_cnt_, cap_col_gcnt_);
    freeDevicePtr(d_planar_occ_, cap_planar_occ_);
    freeDevicePtr(d_planar_offsets_, cap_planar_off_);
    freeDevicePtr(d_scan_block_sums_, cap_scan_blk_);
    freeDevicePtr(d_planar_points_xy_, cap_planar_pts_);
    freeDevicePtr(d_edt_tmp_, cap_edt_tmp_);
    freeDevicePtr(d_edt_dist_, cap_edt_dist_);
    freeDevicePtr(d_edt_v_, cap_edt_v_);
    freeDevicePtr(d_edt_z_, cap_edt_z_);
    freeDevicePtr(d_input_points_, cap_input_pts_);
    freeDevicePtr(d_point_class_, cap_point_class_);
    freeDevicePtr(d_counters_, cap_counters_);
    for(auto & ev : events_){
      if(ev != nullptr){
        cudaEventDestroy(ev);
        ev = nullptr;
      }
    }
    if(stream_ != nullptr){
      cudaStreamDestroy(stream_);
      stream_ = nullptr;
    }
  }

  bool available_ = false;
  std::string unavailable_reason_;
  bool configured_ = false;
  bool has_origin_ = false;
  bool has_stamp_ = false;
  bool has_valid_scene_ = false;
  GpuPose3f last_base_rel_{};
  int origin_ix_ = 0;
  int origin_iy_ = 0;
  int origin_iz_ = 0;
  int polar_num_sectors_ = 0;
  int polar_num_bins_ = 0;
  double t0_sec_ = 0.0;
  double last_stamp_sec_ = 0.0;
  MppiGpuLocalGridConfig config_;
  MppiGpuLocalGridStats stats_;
  MppiPlanarObstacleGridView device_view_;

  cudaStream_t stream_ = nullptr;
  cudaEvent_t events_[5]{nullptr, nullptr, nullptr, nullptr, nullptr};

  float * d_log_odds_ = nullptr;
  float * d_last_hit_t_ = nullptr;
  float * d_last_seen_t_ = nullptr;
  float * d_surface_z_ = nullptr;
  float * d_frame_miss_lo_ = nullptr;
  float * d_frame_z_sum_ = nullptr;
  unsigned int * d_frame_hit_cnt_ = nullptr;
  uint8_t * d_obs_cand_3d_ = nullptr;
  uint8_t * d_obs_final_3d_ = nullptr;

  unsigned long long * d_polar_min_zr_ = nullptr;
  unsigned int * d_polar_max_z_ord_ = nullptr;
  unsigned int * d_polar_cnt_ = nullptr;
  float * d_polar_ground_z_ = nullptr;
  float * d_polar_ground_z_smooth_ = nullptr;
  uint8_t * d_polar_is_ground_ = nullptr;
  uint8_t * d_polar_sector_has_seed_ = nullptr;

  uint8_t * d_col_label_a_ = nullptr;
  float * d_col_ground_z_a_ = nullptr;
  float * d_col_ground_z_sum_ = nullptr;
  unsigned int * d_col_ground_cnt_ = nullptr;
  uint8_t * active_col_label_ = nullptr;
  float * active_col_ground_z_ = nullptr;

  uint8_t * d_planar_occ_ = nullptr;
  std::uint32_t * d_planar_offsets_ = nullptr;
  std::uint32_t * d_scan_block_sums_ = nullptr;
  double * d_planar_points_xy_ = nullptr;
  float * d_edt_tmp_ = nullptr;
  float * d_edt_dist_ = nullptr;
  int * d_edt_v_ = nullptr;
  float * d_edt_z_ = nullptr;

  MppiGpuPoint3f * d_input_points_ = nullptr;
  uint8_t * d_point_class_ = nullptr;
  unsigned int * d_counters_ = nullptr;

  std::size_t cap_n3_ = 0;
  std::size_t cap_last_hit_ = 0;
  std::size_t cap_last_seen_ = 0;
  std::size_t cap_surf_z_ = 0;
  std::size_t cap_miss_ = 0;
  std::size_t cap_z_sum_ = 0;
  std::size_t cap_hit_cnt_ = 0;
  std::size_t cap_obs_cand_ = 0;
  std::size_t cap_obs_final_ = 0;
  std::size_t cap_polar_min_zr_ = 0;
  std::size_t cap_polar_max_z_ord_ = 0;
  std::size_t cap_polar_cnt_ = 0;
  std::size_t cap_polar_ground_z_ = 0;
  std::size_t cap_polar_ground_z_smooth_ = 0;
  std::size_t cap_polar_is_ground_ = 0;
  std::size_t cap_polar_sector_has_seed_ = 0;
  std::size_t cap_col_la_ = 0;
  std::size_t cap_col_gza_ = 0;
  std::size_t cap_col_gzsum_ = 0;
  std::size_t cap_col_gcnt_ = 0;
  std::size_t cap_planar_occ_ = 0;
  std::size_t cap_planar_off_ = 0;
  std::size_t cap_scan_blk_ = 0;
  std::size_t cap_planar_pts_ = 0;
  std::size_t cap_edt_tmp_ = 0;
  std::size_t cap_edt_dist_ = 0;
  std::size_t cap_edt_v_ = 0;
  std::size_t cap_edt_z_ = 0;
  std::size_t cap_input_pts_ = 0;
  std::size_t cap_point_class_ = 0;
  std::size_t cap_counters_ = 0;
};

}  // namespace

std::unique_ptr<MppiGpuLocalGrid> makeMppiGpuLocalGrid()
{
  return std::make_unique<MppiGpuLocalGridCuda>();
}

}  // namespace local_planner
