#include "../include/go2_self_exploration/frontier_explorer.hpp"
#include "../include/go2_self_exploration/robot_utils.h"


using namespace robot_utils;

namespace go2_self_exploration {

    bool FrontierExplorer::isFrontierCell(const nav_msgs::msg::OccupancyGrid& map, Point2D point) const
    {
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);
        const int column = static_cast<int>(point.x);
        const int row = static_cast<int>(point.y);

        if (column < 0 || column >= width || row < 0 || row >= height)
        {
            return false;
        }

        const int index = row * width + column;
        if (!isFree(map.data[index]))
        {
            return false;
        }

        for (const auto& direction : directions)
        {
            const Point2D offset = robot_utils::coordinateFromDirection(direction);
            const int neighbor_column = column + static_cast<int>(offset.x);
            const int neighbor_row = row + static_cast<int>(offset.y);
            if (neighbor_column < 0 || neighbor_column >= width || neighbor_row < 0 || neighbor_row >= height)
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
                const Point2D cell{static_cast<double>(column), static_cast<double>(row)};
                if (isFrontierCell(map, cell))
                {
                    frontier_cells.push_back(cell);
                }
            }
        }

        return frontier_cells;
    }

    Point2D FrontierExplorer::calculateCentroid(const std::vector<Point2D>& points) const
    {
        double sum_x = 0.0;
        double sum_y = 0.0;

        if (points.empty()) {
            return Point2D{sum_x, sum_y};
        }

        for (const auto& point : points) {
            sum_x += point.x;
            sum_y += point.y;
        }

        return Point2D{sum_x / points.size(), sum_y / points.size()};
    }

    std::vector<FrontierCluster> FrontierExplorer::clusterFrontiers(
        const nav_msgs::msg::OccupancyGrid& map,
        const std::vector<Point2D>& frontier_cells) const
    {
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);

        std::vector<bool> is_frontier(static_cast<std::size_t>(width * height), false);
        for (const auto& cell : frontier_cells) {
            const int column = static_cast<int>(cell.x);
            const int row = static_cast<int>(cell.y);
            is_frontier[row * width + column] = true;
        }

        std::vector<bool> visited(static_cast<std::size_t>(width * height), false);
        std::vector<FrontierCluster> clusters;

        for (const auto& start : frontier_cells) {
            const int start_column = static_cast<int>(start.x);
            const int start_row = static_cast<int>(start.y);
            const int start_index = start_row * width + start_column;

            if (visited[start_index]) {
                continue;
            }

            FrontierCluster cluster;
            std::vector<Point2D> queue;
            queue.push_back(start);
            visited[start_index] = true;

            while (!queue.empty())
            {
                const Point2D current = queue.back();
                queue.pop_back();
                cluster.cells.push_back(current);

                const int column = static_cast<int>(current.x);
                const int row = static_cast<int>(current.y);
                for (const auto& direction : directions)
                {
                    const Point2D offset = robot_utils::coordinateFromDirection(direction);
                    const int neighbor_column = column + static_cast<int>(offset.x);
                    const int neighbor_row = row + static_cast<int>(offset.y);
                    if (neighbor_row < 0 || neighbor_row >= height || neighbor_column < 0 || neighbor_column >= width)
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
                        Point2D{static_cast<double>(neighbor_column), static_cast<double>(neighbor_row)}
                    );
                }
            }

            if (cluster.cells.size() < MIN_FRONTIER_CLUSTER_SIZE)
            {
                continue;
            }

            // Centroïde en coordonnées de grille (ne pas convertir ici,
            // findNextGoal fait la conversion vers le monde une seule fois).
            cluster.centroid = calculateCentroid(cluster.cells);
            clusters.push_back(cluster);
        }

        return clusters;
    }

    Point2D FrontierExplorer::cellToWorld(const nav_msgs::msg::OccupancyGrid& map, Point2D cell) const
    {
        const double cell_size = map.info.resolution;
        const double x = map.info.origin.position.x + cell.x * cell_size + cell_size / 2.0;
        const double y = map.info.origin.position.y + cell.y * cell_size + cell_size / 2.0;

        return Point2D{x, y};
    }

    std::optional<Point2D> FrontierExplorer::findValidGoalCell(
        const nav_msgs::msg::OccupancyGrid& map, const Point2D& centroid) const
    {
        const int center_column = static_cast<int>(std::round(centroid.x));
        const int center_row = static_cast<int>(std::round(centroid.y));
        constexpr int search_radius = 10;

        for (int radius = 0; radius <= search_radius; ++radius)
        {
            for (int dy = -radius; dy <= radius; ++dy)
            {
                for (int dx = -radius; dx <= radius; ++dx)
                {
                    if (std::max(std::abs(dx), std::abs(dy)) != radius)
                    {
                        continue;
                    }

                    const int column = center_column + dx;
                    const int row = center_row + dy;
                    if (column < 0 || column >= static_cast<int>(map.info.width) ||
                        row < 0 || row >= static_cast<int>(map.info.height))
                    {
                        continue;
                    }

                    const std::size_t index =
                        static_cast<std::size_t>(row) * map.info.width + static_cast<std::size_t>(column);
                    if (map.data[index] == static_cast<int>(CaseStatus::Free))
                    {
                        return Point2D{static_cast<double>(column), static_cast<double>(row)};
                    }
                }
            }
        }

        return std::nullopt;
    }

    double FrontierExplorer::computeUtility(double distance, std::size_t cluster_size) const
    {
        constexpr double kEpsilon = 0.1; // évite division par zéro
        // Grand cluster proche = très désirable.
        // Petit cluster lointain = peu désirable.
        return static_cast<double>(cluster_size) / (distance + kEpsilon);
    }

    std::optional<geometry_msgs::msg::PoseStamped>
    FrontierExplorer::findNextGoal(
        const nav_msgs::msg::OccupancyGrid& map,
        const Point2D& robot_position,
        const std::vector<Point2D>& banned_goals,
        double ban_radius) const
    {
        // 1. Trouver toutes les cellules frontier.
        const auto frontier_cells = findFrontierCells(map);
        if (frontier_cells.empty()) {
            return std::nullopt;
        }

        // 2. Regrouper les cellules en clusters.
        const auto clusters = clusterFrontiers(map, frontier_cells);
        if (clusters.empty()) {
            return std::nullopt;
        }

        // 3. Choisir le cluster avec la meilleure utilité
        //    (compromis distance / taille), en excluant les buts bannis.
        const FrontierCluster* best_cluster = nullptr;
        double best_utility = -1.0;

        for (const auto& cluster : clusters)
        {
            const auto cluster_world_position = cellToWorld(map, cluster.centroid);

            const bool is_banned = std::any_of(
                banned_goals.begin(), banned_goals.end(),
                [&](const Point2D& banned) {
                    const double dx = cluster_world_position.x - banned.x;
                    const double dy = cluster_world_position.y - banned.y;
                    return (dx * dx + dy * dy) < (ban_radius * ban_radius);
                });
            if (is_banned) {
                continue;
            }

            const double dx = cluster_world_position.x - robot_position.x;
            const double dy = cluster_world_position.y - robot_position.y;
            const double distance = std::sqrt(dx * dx + dy * dy);

            if (distance < MIN_FRONTIER_DISTANCE) {
                continue; // trop proche pour justifier un nouveau goal
            }

            const double utility = computeUtility(distance, cluster.cells.size());
            if (utility > best_utility)
            {
                best_utility = utility;
                best_cluster = &cluster;
            }
        }

        if (best_cluster == nullptr) {
            return std::nullopt;
        }

        // 4. Trouver la cellule du cluster la plus proche du centroïde
        //    (les deux sont en coordonnées de grille ici, comparaison cohérente).
        Point2D goal_cell = best_cluster->cells.front();
        double best_cell_distance_squared = std::numeric_limits<double>::max();

        for (const auto& cell : best_cluster->cells)
        {
            const double dx = cell.x - best_cluster->centroid.x;
            const double dy = cell.y - best_cluster->centroid.y;
            const double distance_squared = dx * dx + dy * dy;

            if (distance_squared < best_cell_distance_squared)
            {
                best_cell_distance_squared = distance_squared;
                goal_cell = cell;
            }
        }

        // 5. Convertir la cellule de grille en coordonnées monde.
        const auto goal_position = cellToWorld(map, goal_cell);

        // 6. Construire le goal Nav2.
        geometry_msgs::msg::PoseStamped goal;
        goal.header.frame_id = map.header.frame_id;
        goal.pose.position.x = goal_position.x;
        goal.pose.position.y = goal_position.y;
        goal.pose.position.z = 0.0;
        goal.pose.orientation.x = 0.0;
        goal.pose.orientation.y = 0.0;
        goal.pose.orientation.z = 0.0;
        goal.pose.orientation.w = 1.0;

        return goal;
    }

}