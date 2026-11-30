// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/color_segmenter.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

#include "go2_semantic_mapping/shape_analysis.hpp"

namespace go2_semantic_mapping
{

namespace
{

cv::Mat hue_mask(const cv::Mat & hsv, const HueRange & hue, const CategoryDefinition & definition)
{
  cv::Mat mask;
  cv::inRange(
    hsv,
    cv::Scalar(hue.low, definition.min_saturation, definition.min_value),
    cv::Scalar(hue.high, definition.max_saturation, MAX_CHANNEL),
    mask);
  return mask;
}

cv::Mat category_mask(const cv::Mat & hsv, const CategoryDefinition & definition)
{
  cv::Mat mask = hue_mask(hsv, definition.primary_hue, definition);
  if (definition.secondary_hue.low >= 0) {
    mask |= hue_mask(hsv, definition.secondary_hue, definition);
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

    std::vector<int> piece_labels;
    std::vector<cv::Rect> piece_boxes;
    for (int label = 1; label < count; ++label) {
      if (stats.at<int>(label, cv::CC_STAT_AREA) < MIN_PIECE_AREA) {
        continue;
      }
      piece_labels.push_back(label);
      piece_boxes.emplace_back(
        stats.at<int>(label, cv::CC_STAT_LEFT), stats.at<int>(label, cv::CC_STAT_TOP),
        stats.at<int>(label, cv::CC_STAT_WIDTH), stats.at<int>(label, cv::CC_STAT_HEIGHT));
    }

    for (const auto & group : group_pieces(piece_boxes)) {
      cv::Rect box = piece_boxes[group.front()];
      int area = 0;
      for (const int piece : group) {
        box |= piece_boxes[piece];
        area += stats.at<int>(piece_labels[piece], cv::CC_STAT_AREA);
      }
      if (area < config.min_blob_area || box.height < MIN_GROUP_HEIGHT ||
        touches_border(box, mask.size()))
      {
        continue;
      }

      cv::Mat group_mask = cv::Mat::zeros(box.size(), CV_8UC1);
      const cv::Mat group_labels = labels(box);
      for (const int piece : group) {
        group_mask.setTo(MAX_CHANNEL, group_labels == piece_labels[piece]);
      }
      if (!matches_shape(measure_shape(group_mask), definition.shape)) {
        continue;
      }

      blobs.push_back(
        {
          definition.category,
          (box.x + box.width / 2.0) * scale,
          box.width * scale,
          box.height * scale,
          area,
          std::min(1.0, area / full_confidence_area),
        });
    }
  }
  return blobs;
}

}  // namespace go2_semantic_mapping
