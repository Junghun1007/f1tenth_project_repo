// Copied from src/multiclass_yolo/include/multiclass_yolo/tensorrt_yolox_backend.hpp (origin/1113ML)
#ifndef CONE_DRIVE_TEST_COPIED__TENSORRT_YOLOX_BACKEND_HPP_
#define CONE_DRIVE_TEST_COPIED__TENSORRT_YOLOX_BACKEND_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <functional>
#include <string>

namespace auto_control::drive {

struct TensorRtInferenceTiming
{
  std::uint64_t input_transfer_nanoseconds{0U};
  std::uint64_t preprocessing_nanoseconds{0U};
  std::uint64_t execution_nanoseconds{0U};
  std::uint64_t output_transfer_nanoseconds{0U};
};

class TensorRtYoloxBackend
{
public:
  TensorRtYoloxBackend(
    const std::string & model_path,
    const std::string & engine_cache_path,
    const std::string & engine_precision,
    int input_width,
    int input_height,
    std::size_t workspace_size_bytes,
    std::function<void(const std::string &)> progress = {}, bool packed_segmentation = false);
  ~TensorRtYoloxBackend();

  TensorRtYoloxBackend(const TensorRtYoloxBackend &) = delete;
  TensorRtYoloxBackend & operator=(const TensorRtYoloxBackend &) = delete;
  TensorRtYoloxBackend(TensorRtYoloxBackend &&) noexcept;
  TensorRtYoloxBackend & operator=(TensorRtYoloxBackend &&) noexcept;

  TensorRtInferenceTiming infer(
    const float * input,
    std::size_t input_element_count,
    float * output,
    std::size_t output_element_count);
  // auto_control: 이미 GPU에 있는 원본 NV12(동기화 끝난 버퍼, UV는 height×pitch 위치)로 바로 전처리·추론 (업로드 없음)
  TensorRtInferenceTiming infer_nv12_device(
    const std::uint8_t * device_nv12,
    std::size_t pitch,
    int source_width,
    int source_height,
    int roi_left,
    int roi_top,
    int roi_width,
    int roi_height,
    float * output,
    std::size_t output_element_count);
  TensorRtInferenceTiming infer_nv12(
    const std::uint8_t * nv12,
    std::size_t data_size,
    std::size_t source_stride,
    int source_width,
    int source_height,
    int roi_left,
    int roi_top,
    int roi_width,
    int roi_height,
    float * output,
    std::size_t output_element_count);

  TensorRtInferenceTiming infer_seg_nv12(
    const std::uint8_t * nv12, std::size_t size, std::size_t stride, int w, int h,
    int left, int top, int roi_w, int roi_h, std::uint16_t * packed, std::size_t count);
  TensorRtInferenceTiming infer_seg_nv12_device(
    const std::uint8_t * nv12, std::size_t pitch, int w, int h, std::uint16_t * packed, std::size_t count);

  int output_row_count() const noexcept;
  int output_column_count() const noexcept;
  const std::string & engine_cache_path() const noexcept;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace auto_control::drive

#endif  // CONE_DRIVE_TEST_COPIED__TENSORRT_YOLOX_BACKEND_HPP_
