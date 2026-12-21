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

#ifndef CSS_WIDTH_HPP_
#define CSS_WIDTH_HPP_

#include <optional>
#include <string>

namespace autoware::state_overlay_rviz_plugin
{

/// @brief Width of a box as the CSS `width` property gives it.
struct CssWidth
{
  enum class Unit {
    /// `auto`: as wide as the content.
    AUTO,
    /// A length in pixels, e.g. `400px`.
    PIXEL,
    /// A percentage of the width of the containing block, e.g. `50%`.
    PERCENT,
  };

  Unit unit{Unit::AUTO};
  /// Number in front of the unit. Not used by Unit::AUTO.
  double value{0.0};
};

/// @brief Parses `auto`, a length like `400px` or a percentage like `50%`, ignoring case and the
/// spaces around it. A number without a unit is taken as pixels, which CSS only allows for 0.
/// @return std::nullopt if the text is none of these, or if the number is negative.
std::optional<CssWidth> parseCssWidth(const std::string & text);

/// @brief Returns the width in pixels, rounded, or 0 for a width that follows from the content.
/// @param container_width Width of the containing block in pixels, which a percentage refers to.
/// A percentage of a container without a width follows from the content, as in CSS.
int resolveCssWidth(const CssWidth & width, int container_width);

}  // namespace autoware::state_overlay_rviz_plugin

#endif  // CSS_WIDTH_HPP_
