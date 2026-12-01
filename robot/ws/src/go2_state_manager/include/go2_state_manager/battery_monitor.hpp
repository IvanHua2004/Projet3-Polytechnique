// Copyright 2026 INF3995-102
#pragma once

#include <chrono>
#include <cstdint>

#include "go2_state_manager/battery_model.hpp"
#include "go2_state_manager/constants.hpp"

namespace go2_state_manager
{

class BatteryMonitor
{
public:
  explicit BatteryMonitor(
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now());

  void configure(
    double initial_percent, bool lock_percent, double idle_drain,
    double moving_drain, double low_threshold);

  // Updates battery discharge and returns true when battery reaches MIN_BATTERY_PERCENT.
  bool update(std::chrono::steady_clock::time_point now, bool moving, bool can_discharge);

  // Marks battery as depleted once; returns true on the first transition to depleted.
  bool try_mark_depleted();

  bool should_trigger_return_home(uint8_t state, bool mission_pending, bool away_from_home);
  void on_return_home_started();

  bool set_low_threshold(double threshold);

  double percent() const;
  void set_percent(double percent);
  double low_threshold() const;
  bool is_low() const;
  bool is_depleted() const;
  double total_discharged() const;
  bool return_sent() const;
  void set_last_update(std::chrono::steady_clock::time_point time_point);

private:
  double initial_percent_{defaults::INITIAL_BATTERY_PERCENT};
  bool lock_percent_{defaults::LOCK_BATTERY_PERCENT};
  double percent_{defaults::INITIAL_BATTERY_PERCENT};
  bool depleted_{false};
  double low_threshold_{defaults::LOW_BATTERY_THRESHOLD};
  double total_discharged_{0.0};
  BatteryDrain drain_{
    defaults::IDLE_DRAIN_PERCENT_PER_SECOND,
    defaults::MOVING_DRAIN_PERCENT_PER_SECOND};
  bool return_sent_{false};
  std::chrono::steady_clock::time_point last_update_;
};

}  // namespace go2_state_manager
