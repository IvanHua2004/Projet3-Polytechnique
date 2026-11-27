#pragma once

#include <vector>

#include <opencv2/core.hpp>

#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

struct Blob
{
  Category category;
  double center_x;
  double width;
  int area;
  double confidence;
};

struct SegmenterConfig
{
  int process_width{DEFAULT_PROCESS_WIDTH};
  int min_blob_area{DEFAULT_MIN_BLOB_AREA};
};

std::vector<Blob> segment(const cv::Mat & bgr, const SegmenterConfig & config = {});

}  // namespace go2_semantic_mapping
