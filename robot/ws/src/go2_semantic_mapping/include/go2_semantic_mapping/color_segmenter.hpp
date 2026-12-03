// Copyright 2026 INF3995-102
#pragma once

#include <vector>

#include <opencv2/core.hpp>

#include "go2_semantic_mapping/constants.hpp"

namespace go2_semantic_mapping
{

// An object of interest found in an image, in the image's own pixels.
struct Blob
{
  Category category;
  double center_x;
  double width;
  double height;
  int area;
  double confidence;
};

struct SegmenterConfig
{
  int process_width{DEFAULT_PROCESS_WIDTH};
  int min_blob_area{DEFAULT_MIN_BLOB_AREA};
};

// The share of the mask's pixels painted in the `colours` most common exact
// colours of `bgr`, which has the mask's size.
double dominant_colour_share(const cv::Mat & bgr, const cv::Mat & mask, int colours);

std::vector<Blob> segment(const cv::Mat & bgr, const SegmenterConfig & config = {});

}  // namespace go2_semantic_mapping
