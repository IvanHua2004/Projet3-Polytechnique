#include "go2_semantic_mapping/color_segmenter.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

namespace go2_semantic_mapping
{

namespace
{

cv::Mat hue_mask(const cv::Mat & hsv, const HueRange & hue, int min_saturation)
{
  cv::Mat mask;
  cv::inRange(
    hsv,
    cv::Scalar(hue.low, min_saturation, MIN_VALUE),
    cv::Scalar(hue.high, MAX_CHANNEL, MAX_CHANNEL),
    mask);
  return mask;
}

cv::Mat category_mask(const cv::Mat & hsv, const CategoryDefinition & definition)
{
  cv::Mat mask = hue_mask(hsv, definition.primary_hue, definition.min_saturation);
  if (definition.secondary_hue.low >= 0) {
    mask |= hue_mask(hsv, definition.secondary_hue, definition.min_saturation);
  }
  return mask;
}

}  // namespace

std::vector<Blob> segment(const cv::Mat & bgr, const SegmenterConfig & config)
{
  std::vector<Blob> blobs;
  if (bgr.empty() || bgr.type() != CV_8UC3 || config.process_width <= 0) {
    return blobs;
  }

  cv::Mat resized = bgr;
  double scale = 1.0;
  if (bgr.cols > config.process_width) {
    scale = static_cast<double>(bgr.cols) / config.process_width;
    const int height = std::max(1, static_cast<int>(std::lround(bgr.rows / scale)));
    cv::resize(bgr, resized, cv::Size(config.process_width, height), 0.0, 0.0, cv::INTER_AREA);
  }

  cv::Mat hsv;
  cv::cvtColor(resized, hsv, cv::COLOR_BGR2HSV);
  const cv::Mat kernel = cv::getStructuringElement(
    cv::MORPH_RECT, cv::Size(OPENING_KERNEL_SIZE, OPENING_KERNEL_SIZE));
  const double full_confidence_area =
    std::max(1, config.min_blob_area * FULL_CONFIDENCE_AREA_FACTOR);

  for (const auto & definition : CATEGORIES) {
    cv::Mat mask = category_mask(hsv, definition);
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids);
    for (int label = 1; label < count; ++label) {
      const int area = stats.at<int>(label, cv::CC_STAT_AREA);
      if (area < config.min_blob_area) {
        continue;
      }
      blobs.push_back(
        {
          definition.category,
          centroids.at<double>(label, 0) * scale,
          stats.at<int>(label, cv::CC_STAT_WIDTH) * scale,
          area,
          std::min(1.0, area / full_confidence_area),
        });
    }
  }
  return blobs;
}

}  // namespace go2_semantic_mapping
