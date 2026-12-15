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

#include <cmath>
#include <deque>
#include <optional>

namespace autoware::line_graph_overlay_rviz_plugin
{

/// @brief Rate of change per second of a sampled value, e.g. the jerk of an acceleration.
///
/// The difference between two consecutive samples amplifies the noise and the quantization of the
/// value, so the rate is the slope between the newest sample and the newest sample that is at
/// least `window` older. This averages the rate over the window and delays it by half the window.
class RateOfChange
{
public:
  /// @param time Time of the sample in seconds. It has to come from the source of the value, e.g.
  /// the stamp of the message, because the rate is only as accurate as the time difference.
  /// @param window Time span in seconds over which the rate is taken. With 0, or as long as no
  /// sample is that old, the oldest sample that is kept is used, which is the previous sample for
  /// a window of 0.
  /// @return std::nullopt if there is no rate for this sample: it is the first one, or its time is
  /// not later than the one of the previous sample.
  std::optional<double> update(const double time, const double value, const double window)
  {
    if (!std::isfinite(time) || !std::isfinite(value)) {
      reset();
      return std::nullopt;
    }
    if (!samples_.empty() && time <= samples_.back().time) {
      if (time < samples_.back().time) {
        // The time went back, e.g. a rosbag was restarted, so the older samples do not apply.
        reset();
        samples_.push_back({time, value});
      }
      return std::nullopt;
    }

    samples_.push_back({time, value});
    // The previous sample is always kept, and so is the newest sample that is `window` old.
    while (samples_.size() >= 3 && samples_[1].time <= time - window) {
      samples_.pop_front();
    }
    if (samples_.size() < 2) {
      return std::nullopt;
    }
    return (value - samples_.front().value) / (time - samples_.front().time);
  }

  /// @brief Forgets the samples, e.g. where the value is interrupted.
  void reset() { samples_.clear(); }

private:
  struct Sample
  {
    double time;
    double value;
  };

  std::deque<Sample> samples_;
};

}  // namespace autoware::line_graph_overlay_rviz_plugin

#endif  // RATE_OF_CHANGE_HPP_
