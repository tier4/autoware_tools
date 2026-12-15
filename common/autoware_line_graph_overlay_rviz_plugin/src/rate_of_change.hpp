// Copyright 2026 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef RATE_OF_CHANGE_HPP_
#define RATE_OF_CHANGE_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <deque>
#include <optional>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief Rate of change per second of a sampled value, e.g. the jerk of an acceleration, by the
/// central difference.
///
/// The rate at a sample is the slope between a later and an earlier sample, about half the window
/// away on each side. Unlike the slope between the newest sample and an older one, it is not
/// shifted in time: a peak of the rate is at the time of the change that causes it. The rate of a
/// sample is therefore only known once the samples half the window later have arrived, so the rate
/// lags behind the value by half the window.
class RateOfChange
{
public:
  /// @brief Rate at one of the samples.
  struct Point
  {
    /// `time` that was given for the sample, e.g. when it was received.
    double time;
    /// Rate of change per second.
    double rate;
  };

  /// @param stamp Time of the sample in seconds. It has to come from the source of the value, e.g.
  /// the stamp of the message, because the rate is only as accurate as the time difference.
  /// @param time Time at which the rate of the sample is placed, e.g. its time of reception. It is
  /// returned with the rate.
  /// @param window Time span in seconds over which the rate is taken, centered on the sample. With
  /// 0 the rate at the previous sample is taken from the samples next to it, which is the shortest
  /// central difference.
  /// @return The rate at the sample that lies half the window before this one, or std::nullopt if
  /// it is not known yet: there are not enough samples, or the stamp of this one is not later than
  /// the one of the previous sample.
  std::optional<Point> update(
    const double stamp, const double value, const double time, const double window)
  {
    if (!std::isfinite(stamp) || !std::isfinite(value)) {
      reset();
      return std::nullopt;
    }
    if (!samples_.empty() && stamp <= samples_.back().stamp) {
      if (stamp < samples_.back().stamp) {
        // The time went back, e.g. a rosbag was restarted, so the older samples do not apply.
        reset();
        samples_.push_back({stamp, value, time});
      }
      return std::nullopt;
    }
    samples_.push_back({stamp, value, time});

    const double half_window = std::max(window, 0.0) / 2.0;
    const std::size_t newest = samples_.size() - 1;
    // The center is the latest sample that is half the window older than the newest one, and the
    // earliest is the latest sample that is half the window older than the center. Each of them is
    // at least one sample older than the next one.
    const auto latest_before = [this](const std::size_t index, const double latest_stamp) {
      std::size_t found = index - 1;
      while (found > 0 && samples_[found].stamp > latest_stamp) {
        --found;
      }
      return found;
    };
    if (newest < 2) {
      return std::nullopt;
    }
    const std::size_t center = latest_before(newest, samples_[newest].stamp - half_window);
    if (center < 1 || samples_[center].stamp > samples_[newest].stamp - half_window) {
      return std::nullopt;  // the window is not filled yet
    }
    const std::size_t earliest = latest_before(center, samples_[center].stamp - half_window);
    if (samples_[earliest].stamp > samples_[center].stamp - half_window) {
      return std::nullopt;  // the window is not filled yet
    }

    const Sample & late = samples_[newest];
    const Sample & early = samples_[earliest];
    const Point point{
      samples_[center].time, (late.value - early.value) / (late.stamp - early.stamp)};
    // The samples before the earliest one are not needed for later samples.
    samples_.erase(samples_.begin(), samples_.begin() + static_cast<std::ptrdiff_t>(earliest));
    return point;
  }

  /// @brief Forgets the samples, e.g. where the value is interrupted.
  void reset() { samples_.clear(); }

private:
  struct Sample
  {
    double stamp;
    double value;
    double time;
  };

  std::deque<Sample> samples_;
};

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // RATE_OF_CHANGE_HPP_
