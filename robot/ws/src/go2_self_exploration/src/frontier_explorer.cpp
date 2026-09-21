#include <go2_self_exploration/frontier_explorer.hpp>
#include "go2_self_exploration/robot_utils.h"

namespace robot_utils {
    struct Point2D;
}

using namespace robot_utils;

namespace go2_self_exploration {
    
    bool FrontierExplorer::isFrontierCell(const nav_msgs::msg::OccupancyGrid& map, Point2D point) const
    {
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);
        if (point.x < 0 || point.x >= height || point.y < 0 || point.y >= width)
        {
            return false;
        }

        const int index = point.x * width + point.y;
        if (!isFree(map.data[index]))
        {
            return false;
        }

        for (const auto& direction : directions)
        {
            const Point2D offset = robot_utils::coordinateFromDirection(direction);
            const int neighbor_column = point.y + static_cast<int>(offset.x);
            const int neighbor_row = point.x + static_cast<int>(offset.y);

            if (neighbor_row < 0 || neighbor_row >= height || neighbor_column < 0 || neighbor_column >= width)
            {
                continue;
            }

            const int neighbor_index = neighbor_row * width + neighbor_column;
            if (isUnknown(map.data[neighbor_index]))
            {
                return true;
            }
        }

        return false;
    }

    std::vector<Point2D> FrontierExplorer::findFrontierCells(const nav_msgs::msg::OccupancyGrid& map) const
    {
        std::vector<Point2D> frontier_cells;
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);

        for (int row = 0; row < height; ++row)
        {
            for (int column = 0; column < width; ++column)
            {
                if (isFrontierCell(map, row, column))
                {
                    frontier_cells.push_back(Point2D{static_cast<double>(column), static_cast<double>(row)});
                }
            }
        }

        return frontier_cells;
    }

    Point2D FrontierExplorer::calculateCentroid(const std::vector<Point2D>& points) const
    {
        double sum_x = 0.0;
        double sum_y = 0.0;

        if (points.empty())
        {
            return Point2D{sum_x, sum_y};
        }

        for (const auto& point : points)
        {
            sum_x += point.x;
            sum_y += point.y;
        }

        return Point2D{sum_x / points.size(), sum_y / points.size()};
    }

    std::vector<FrontierCluster> FrontierExplorer::clusterFrontiers(const nav_msgs::msg::OccupancyGrid& map,
                                                                    const std::vector<Point2D>& frontier_cells) const
    {
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);

        /*
         * Tableau permettant de savoir rapidement
         * si une cellule est une frontier.
         *
         * index = row * width + column
         */
        std::vector<bool> is_frontier(static_cast<std::size_t>(width * height), false);

        for (const auto& cell : frontier_cells)
        {
            const int column = static_cast<int>(cell.x);
            const int row = static_cast<int>(cell.y);

            is_frontier[row * width + column] = true;
        }

        // Permet d'éviter de visiter deux fois une cellule.
        std::vector<bool> visited(static_cast<std::size_t>(width * height), false);
        std::vector<robot_utils::FrontierCluster> clusters;

        /*
         * On parcourt toutes les cellules frontier.
         *
         * Chaque cellule non visitée devient le début
         * d'un nouveau flood fill.
         */
        for (const auto& start : frontier_cells)
        {
            const int start_column =
                static_cast<int>(start.x);

            const int start_row =
                static_cast<int>(start.y);

            const int start_index =
                start_row * width + start_column;

            if (visited[start_index])
            {
                continue;
            }

            FrontierCluster cluster;
            std::vector<Point2D> queue;

            queue.push_back(start);
            visited[start_index] = true;

            // Flood fill
            while (!queue.empty())
            {
                const Point2D current = queue.back();
                queue.pop_back();
                cluster.cells.push_back(current);

                const int column = static_cast<int>(current.x);
                const int row = static_cast<int>(current.y);

                for (const auto& direction : robot_utils::directions)
                {
                    const Point2D offset = robot_utils::coordinateFromDirection(direction);
                    const int neighbor_column = column + static_cast<int>(offset.x);
                    const int neighbor_row = row + static_cast<int>(offset.y);

                    if (neighbor_row < 0 ||
                        neighbor_row >= height ||
                        neighbor_column < 0 ||
                        neighbor_column >= width)
                    {
                        continue;
                    }

                    const int neighbor_index = neighbor_row * width + neighbor_column;
                    if (!is_frontier[neighbor_index] || visited[neighbor_index])
                    {
                        continue;
                    }

                    visited[neighbor_index] = true;

                    queue.push_back(
                        Point2D{
                            static_cast<double>(neighbor_column),
                            static_cast<double>(neighbor_row)
                        }
                    );
                }
            }

            const Point2D centroid = calculateCentroid(cluster.cells);
            cluster.centroid = cellToWorld(map, centroid);
            clusters.push_back(cluster);
        }

        return clusters;
    }

    Point2D FrontierExplorer::cellToWorld(const nav_msgs::msg::OccupancyGrid& map, double row, double column) const
    {
        const double resolution = map.info.resolution;
        const double x = map.info.origin.position.x + (column + 0.5) * resolution;
        const double y = map.info.origin.position.y + (row + 0.5) * resolution;

        return Point2D{x, y};
    }
}
