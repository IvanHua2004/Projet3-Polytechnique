// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/color_segmenter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <numeric>
#include <unordered_map>
#include <vector>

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

double dominant_colour_share(const cv::Mat & bgr, const cv::Mat & mask, int colours)
{
  std::unordered_map<std::uint32_t, int> counts;
  int total = 0;
  for (int row = 0; row < mask.rows; ++row) {
    const auto * inside = mask.ptr<std::uint8_t>(row);
    const auto * pixel = bgr.ptr<cv::Vec3b>(row);
    for (int col = 0; col < mask.cols; ++col) {
      if (inside[col] == 0) {
        continue;
      }
      const cv::Vec3b & colour = pixel[col];
      ++counts[(static_cast<std::uint32_t>(colour[0]) << 16) |
        (static_cast<std::uint32_t>(colour[1]) << 8) | colour[2]];
      ++total;
    }
  }
  if (total == 0) {
    return 0.0;
  }

  std::vector<int> sizes;
  sizes.reserve(counts.size());
  for (const auto & entry : counts) {
    sizes.push_back(entry.second);
  }
  const auto kept = sizes.begin() + std::min<std::ptrdiff_t>(std::max(0, colours), sizes.size());
  std::partial_sort(sizes.begin(), kept, sizes.end(), std::greater<>());
  return static_cast<double>(std::accumulate(sizes.begin(), kept, 0)) / total;
}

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
      if (!matches_shape(measure_shape(group_mask), definition.shape) ||
        dominant_colour_share(resized(box), group_mask, PLAIN_COLOUR_COUNT) > MAX_PLAIN_SHARE)
      {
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
