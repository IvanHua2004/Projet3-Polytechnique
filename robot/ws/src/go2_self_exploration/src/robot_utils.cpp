#include "go2_self_exploration/robot_utils.h"

namespace robot_utils {
    bool isUnknown(const int value) noexcept {
        return value == static_cast<int>(CaseStatus::Unknown);
    }

    bool isFree(const int value) noexcept {
        return value == static_cast<int>(CaseStatus::Free);
    }

    bool isObstacle(const int value) noexcept {
        return value == static_cast<int>(CaseStatus::Obstacle);
    }

    Point2D coordinateFromDirection(Direction direction) noexcept {
        switch (direction) {
            case Direction::Up:
                return Point2D{.x = 0, .y = 1};
            case Direction::Down:
                return Point2D{.x = 0, .y = -1};
            case Direction::Left:
                return Point2D{.x = -1, .y = 0};
            case Direction::Right:
                return Point2D{.x = 1, .y = 0};
            case Direction::UpLeft:
                return Point2D{.x = -1, .y = 1};
            case Direction::UpRight:
                return Point2D{.x = 1, .y = 1};
            case Direction::DownLeft:
                return Point2D{.x = -1, .y = -1};
            case Direction::DownRight:
                return Point2D{.x = 1, .y = -1};
            default:
                return Point2D{.x = 0, .y = 0};
        }
    }

    Point2D pointWithDirection(const Point2D& origin, Direction direction) noexcept {
        const auto [x, y] = coordinateFromDirection(direction);
        return Point2D{.x = origin.x + x, .y = origin.y + y};
    }

} // namespace robot_utils
