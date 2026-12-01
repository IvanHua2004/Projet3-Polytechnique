// Copyright 2026 INF3995-102
#include <optional>
#include <string>
#include <utility>

#include "go2_state_manager/state_manager.hpp"

namespace go2_state_manager
{

void StateManager::apply_geofence(std::optional<go2_nav::Geofence> zone)
{
  if (!geofence_->apply(std::move(zone))) {
    return;
  }

  if (state_machine_.is(RobotState::NAVIGATING)) {
    // A patrol walks its whole loop again, the checkpoints behind it too.
    const std::size_t from = patrol_->active() ? 0 : trajectory_->index();
    const auto outside =
      geofence_policy_.first_waypoint_outside(trajectory_->waypoints(), from);
    if (geofence_policy_.entering()) {
      // Sent again towards the new zone at the next tick.
      trajectory_->end(
        TrajectoryStatus::CANCELED,
        geofence_policy_.zone() ?
        "La zone de sécurité a changé" : "La zone de sécurité a été retirée");
    } else if (outside) {
      trajectory_->end(
        TrajectoryStatus::BLOCKED,
        "Le point " + std::to_string(*outside + 1) +
        " est hors de la nouvelle zone de sécurité");
    }
  }
  geofence_policy_.set_reentry_pending(geofence_policy_.zone().has_value());
}

bool StateManager::can_reenter_geofence() const
{
  const bool idle = state_machine_.is(RobotState::IDLE) && !missions_->pending();
  const bool battery_unavailable = battery_monitor_.is_depleted() || is_battery_low();
  const bool nav_ready = readiness_->ready() && readiness_->nav2_server_ready();
  return geofence_policy_.can_reenter(idle, battery_unavailable, nav_ready);
}

void StateManager::enter_geofence_if_outside()
{
  if (!can_reenter_geofence()) {
    return;
  }
  if (const auto entry = geofence_->entry_if_outside()) {
    trajectory_->start({entry->target}, entry->reason, true);
  }
}

void StateManager::reaim_geofence_entry()
{
  if (!state_machine_.is(RobotState::NAVIGATING) || !geofence_policy_.entering() ||
    !geofence_policy_.zone() || trajectory_->waypoints().size() != 1)
  {
    return;
  }
  if (const auto moved = geofence_->moved_entry(trajectory_->waypoints().front())) {
    trajectory_->retarget(*moved);
  }
}

}  // namespace go2_state_manager
