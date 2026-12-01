#ifndef LINE_DETACTOR__CUDA_LANE_PIPELINE_HPP_
#define LINE_DETACTOR__CUDA_LANE_PIPELINE_HPP_

#include <cstddef>
#include <cstdint>

#include <cuda_runtime_api.h>

namespace line_detactor
{

cudaError_t launch_bgr_to_rgb_nchw(
  const std::uint8_t * device_bgr,
  std::size_t bgr_stride,
  float * device_rgb,
  int width,
  int height,
  cudaStream_t stream) noexcept;

cudaError_t launch_accumulate_lane_tile(
  const float * tile_logits, float * frame_logits, float * frame_weights,
  int tile_x, int tile_y, cudaStream_t stream) noexcept;

cudaError_t launch_normalize_lane_tiles(
  float * frame_logits, const float * frame_weights, cudaStream_t stream) noexcept;

cudaError_t launch_lane_labels(
  const float * device_logits,
  // Two uint8 planes: legacy left/right labels, then independent 0/255 stop mask.
  std::uint8_t * device_labels,
  int width,
  int height,
  float left_threshold,
  float right_threshold,
  float stop_line_mask_threshold,
  cudaStream_t stream,
  const std::uint8_t * valid = nullptr) noexcept;

cudaError_t launch_lane_overlay(
  const std::uint8_t * device_bgr,
  const float * device_logits,
  std::uint8_t * device_preview_bgr,
  int width,
  int height,
  float left_threshold,
  float right_threshold,
  float stop_line_mask_threshold,
  float overlay_alpha,
  cudaStream_t stream,
  const std::uint8_t * valid = nullptr) noexcept;

}  // namespace line_detactor

#endif  // LINE_DETACTOR__CUDA_LANE_PIPELINE_HPP_
