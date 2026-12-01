#pragma once

namespace line_detactor::long_range
{

inline constexpr int model_width = 120;
inline constexpr int model_height = 300;
inline constexpr int frame_width = 180;
inline constexpr int frame_height = 350;
inline constexpr int tile_x_step = frame_width - model_width;
inline constexpr int tile_y_step = frame_height - model_height;

}  // namespace line_detactor::long_range
