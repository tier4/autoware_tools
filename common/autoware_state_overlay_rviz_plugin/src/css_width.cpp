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

#include "css_width.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <locale>
#include <sstream>
#include <string>

namespace autoware::state_overlay_rviz_plugin
{

namespace
{
std::string trimmedLowerCase(const std::string & text)
{
  const auto is_space = [](const unsigned char character) { return std::isspace(character) != 0; };
  const auto begin = std::find_if_not(text.begin(), text.end(), is_space);
  const auto end = std::find_if_not(text.rbegin(), text.rend(), is_space).base();
  std::string result = begin < end ? std::string(begin, end) : std::string();
  std::transform(result.begin(), result.end(), result.begin(), [](const unsigned char character) {
    return static_cast<char>(std::tolower(character));
  });
  return result;
}
}  // namespace

std::optional<CssWidth> parseCssWidth(const std::string & text)
{
  const std::string trimmed = trimmedLowerCase(text);
  if (trimmed == "auto") {
    return CssWidth{CssWidth::Unit::AUTO, 0.0};
  }

  // The number is read in the classic locale, so that it does not depend on that of the process.
  std::istringstream stream(trimmed);
  stream.imbue(std::locale::classic());
  double value = 0.0;
  if (!(stream >> value) || !std::isfinite(value) || value < 0.0) {
    return std::nullopt;
  }
  std::string unit;
  std::getline(stream, unit);
  unit = trimmedLowerCase(unit);
  if (unit.empty() || unit == "px") {
    return CssWidth{CssWidth::Unit::PIXEL, value};
  }
  if (unit == "%") {
    return CssWidth{CssWidth::Unit::PERCENT, value};
  }
  return std::nullopt;
}

int resolveCssWidth(const CssWidth & width, const int container_width)
{
  switch (width.unit) {
    case CssWidth::Unit::PIXEL:
      return static_cast<int>(std::lround(width.value));
    case CssWidth::Unit::PERCENT:
      return container_width > 0
               ? static_cast<int>(std::lround(container_width * width.value / 100.0))
               : 0;
    case CssWidth::Unit::AUTO:
    default:
      return 0;
  }
}

}  // namespace autoware::state_overlay_rviz_plugin
