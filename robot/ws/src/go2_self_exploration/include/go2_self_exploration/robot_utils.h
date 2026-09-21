#pragma once

#include <array>
#include <optional>
#include <vector>

#ifndef ROBOT_ROBOT_UTILS_H
#define ROBOT_ROBOT_UTILS_H

namespace robot_utils {

    struct Point2D {
        double x; // col = width
        double y; // row = height

        constexpr bool operator==(const Point2D& other) const noexcept {
            return x == other.x && y == other.y;
        }

        constexpr bool operator!=(const Point2D& other) const noexcept {
            return !(*this == other);
        }
    };

    struct FrontierCluster
    {
        std::vector<Point2D> cells;
        Point2D centroid;
    };

    enum class CaseStatus : int {
        Unknown = -1,
        Free = 0,
        Obstacle = 100
    };

    enum class Direction : int {
        Up,
        Down,
        Left,
        Right,
        UpLeft,
        UpRight,
        DownLeft,
        DownRight
    };

    constexpr std::array<Direction, 8> directions = {
        Direction::Up,
        Direction::Down,
        Direction::Left,
        Direction::Right,
        Direction::UpLeft,
        Direction::UpRight,
        Direction::DownLeft,
        Direction::DownRight
    };

    class RobotUtils {
        public:
            static bool isUnknown(int value) noexcept;
            static bool isFree(int value) noexcept;
            static bool isObstacle(int value) noexcept;
            static Point2D coordinateFromDirection(Direction direction) noexcept;
            static Point2D pointWithDirection(const Point2D& origin, Direction direction) noexcept;
    };

    bool isUnknown(int value) noexcept;
    bool isFree(int value) noexcept;
    bool isObstacle(int value) noexcept;
    Point2D coordinateFromDirection(Direction direction) noexcept;
    Point2D pointWithDirection(const Point2D& origin, Direction direction) noexcept;
} // namespace robot_utils

#endif // ROBOT_ROBOT_UTILS_H