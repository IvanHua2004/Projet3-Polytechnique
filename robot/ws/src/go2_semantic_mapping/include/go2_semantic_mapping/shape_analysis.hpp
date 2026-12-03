// Copyright 2026 INF3995-102
#pragma once

#include <vector>

#include <opencv2/core.hpp>

#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

struct ShapeMeasures
{
  double aspect;
  double taper;
  double fill;
  double gaps;
};

std::vector<std::vector<int>> group_pieces(const std::vector<cv::Rect> & boxes);

ShapeMeasures measure_shape(const cv::Mat & mask);

bool matches_shape(const ShapeMeasures & measures, const ShapeRule & rule);

bool touches_border(const cv::Rect & box, const cv::Size & image);

}  // namespace go2_semantic_mapping
