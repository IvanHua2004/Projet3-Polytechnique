#include "go2_self_exploration/robot_utils.h"

namespace robot_utils {
    struct Point2D;

    bool RobotUtils::isUnknown(const int value) noexcept {
    return value == static_cast<int>(CaseStatus::Unknown);
}

bool RobotUtils::isFree(const int value) noexcept {
    return value == static_cast<int>(CaseStatus::Free);
}

bool RobotUtils::isObstacle(const int value) noexcept {
    return value == static_cast<int>(CaseStatus::Obstacle);
}

Point2D RobotUtils::coordinateFromDirection(Direction direction) noexcept {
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

Point2D RobotUtils::pointWithDirection(const Point2D& origin, Direction direction) noexcept {
    const auto [x, y] = coordinateFromDirection(direction);
    return Point2D{.x = origin.x + x, .y = origin.y + y};
}

bool isUnknown(const int value) noexcept {
    return RobotUtils::isUnknown(value);
}

bool isFree(const int value) noexcept {
    return RobotUtils::isFree(value);
}

bool isObstacle(const int value) noexcept {
    return RobotUtils::isObstacle(value);
}

Point2D coordinateFromDirection(Direction direction) noexcept {
    return RobotUtils::coordinateFromDirection(direction);
}

Point2D pointWithDirection(const Point2D& origin, Direction direction) noexcept {
    return RobotUtils::pointWithDirection(origin, direction);
}

} // namespace robot_utils
