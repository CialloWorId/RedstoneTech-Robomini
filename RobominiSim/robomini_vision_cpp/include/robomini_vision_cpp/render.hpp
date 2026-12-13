// 调试可视化（任务 1 的"标注"、任务 2 的显示内容）。
#pragma once

#include <opencv2/core.hpp>

#include "robomini_vision_cpp/config.hpp"
#include "robomini_vision_cpp/pipeline.hpp"

namespace robomini_vision {

// 把检测/解算结果画到 frame 上；inplace=true 时直接改传入的图
cv::Mat draw_frame_report(const cv::Mat& frame_bgr, const FrameReport& report,
                          const AimParams& params, double fps, bool inplace = false);

}  // namespace robomini_vision
