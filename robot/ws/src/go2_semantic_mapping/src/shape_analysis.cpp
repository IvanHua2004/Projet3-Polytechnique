// Copyright 2026 INF3995-102
#include "go2_semantic_mapping/shape_analysis.hpp"

#include <algorithm>
#include <numeric>
#include <vector>

#include <opencv2/core.hpp>

namespace go2_semantic_mapping
{

namespace
{

int overlap(int start_a, int end_a, int start_b, int end_b)
{
  return std::min(end_a, end_b) - std::max(start_a, start_b);
}

bool belong_together(const cv::Rect & a, const cv::Rect & b)
{
  const int horizontal_overlap = overlap(a.x, a.x + a.width, b.x, b.x + b.width);
  const int vertical_overlap = overlap(a.y, a.y + a.height, b.y, b.y + b.height);

  const bool stacked =
    horizontal_overlap >= MERGE_MIN_OVERLAP_RATIO * std::min(a.width, b.width) &&
    -vertical_overlap <= MERGE_STACK_GAP_RATIO * std::max(a.height, b.height);
  const bool side_by_side =
    vertical_overlap >= MERGE_MIN_OVERLAP_RATIO * std::min(a.height, b.height) &&
    -horizontal_overlap <= MERGE_SIDE_GAP_RATIO * std::max(a.width, b.width);
  return stacked || side_by_side;
}

int find_root(std::vector<int> & parents, int index)
{
  while (parents[index] != index) {
    parents[index] = parents[parents[index]];
    index = parents[index];
  }
  return index;
}

double band_width(const cv::Mat & band)
{
  return static_cast<double>(cv::countNonZero(band)) / band.rows;
}

double gap_share(const cv::Mat & mask)
{
  std::vector<bool> covered(mask.rows);
  for (int row = 0; row < mask.rows; ++row) {
    covered[row] = cv::countNonZero(mask.row(row)) >= MIN_ROW_COVERAGE * mask.cols;
  }
  const auto first = std::find(covered.begin(), covered.end(), true);
  if (first == covered.end()) {
    return 0.0;
  }
  const auto last = std::find(covered.rbegin(), covered.rend(), true).base();
  return static_cast<double>(std::count(first, last, false)) / mask.rows;
}

}  // namespace

std::vector<std::vector<int>> group_pieces(const std::vector<cv::Rect> & boxes)
{
  std::vector<int> parents(boxes.size());
  std::iota(parents.begin(), parents.end(), 0);
  for (std::size_t first = 0; first < boxes.size(); ++first) {
    for (std::size_t second = first + 1; second < boxes.size(); ++second) {
      if (belong_together(boxes[first], boxes[second])) {
        parents[find_root(parents, static_cast<int>(second))] =
          find_root(parents, static_cast<int>(first));
      }
    }
  }

  std::vector<std::vector<int>> groups;
  std::vector<int> group_of_root(boxes.size(), -1);
  for (std::size_t index = 0; index < boxes.size(); ++index) {
    const int root = find_root(parents, static_cast<int>(index));
    if (group_of_root[root] < 0) {
      group_of_root[root] = static_cast<int>(groups.size());
      groups.emplace_back();
    }
    groups[group_of_root[root]].push_back(static_cast<int>(index));
  }
  return groups;
}

ShapeMeasures measure_shape(const cv::Mat & mask)
{
  if (mask.empty() || mask.cols == 0 || mask.rows == 0) {
    return {0.0, 0.0, 0.0, 0.0};
  }
  const int band = std::max(1, mask.rows / TAPER_BAND_DIVISOR);
  const double top = band_width(mask.rowRange(0, band));
  const double bottom = band_width(mask.rowRange(mask.rows - band, mask.rows));
  return {
    static_cast<double>(mask.rows) / mask.cols,
    top / std::max(1.0, bottom),
    static_cast<double>(cv::countNonZero(mask)) / (mask.rows * mask.cols),
    gap_share(mask),
  };
}

bool matches_shape(const ShapeMeasures & measures, const ShapeRule & rule)
{
  return measures.aspect >= rule.min_aspect && measures.aspect <= rule.max_aspect &&
         measures.taper >= rule.min_taper && measures.taper <= rule.max_taper &&
         measures.fill >= rule.min_fill && measures.gaps <= rule.max_gaps;
}

bool touches_border(const cv::Rect & box, const cv::Size & image)
{
  return box.x <= 0 || box.y <= 0 || box.x + box.width >= image.width ||
         box.y + box.height >= image.height;
}

}  // namespace go2_semantic_mapping
