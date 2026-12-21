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

#include <gtest/gtest.h>

namespace
{
using autoware::state_overlay_rviz_plugin::CssWidth;
using autoware::state_overlay_rviz_plugin::parseCssWidth;
using autoware::state_overlay_rviz_plugin::resolveCssWidth;
}  // namespace

TEST(CssWidth, ParsesAuto)
{
  for (const char * text : {"auto", "AUTO", "  Auto  "}) {
    const auto width = parseCssWidth(text);
    ASSERT_TRUE(width) << text;
    EXPECT_EQ(width->unit, CssWidth::Unit::AUTO) << text;
  }
}

TEST(CssWidth, ParsesLengthInPixels)
{
  const auto width = parseCssWidth("400px");
  ASSERT_TRUE(width);
  EXPECT_EQ(width->unit, CssWidth::Unit::PIXEL);
  EXPECT_DOUBLE_EQ(width->value, 400.0);

  EXPECT_DOUBLE_EQ(parseCssWidth(" 320.5 PX ")->value, 320.5);
  // A number without a unit is taken as pixels, which is what is typed first.
  const auto without_unit = parseCssWidth("400");
  ASSERT_TRUE(without_unit);
  EXPECT_EQ(without_unit->unit, CssWidth::Unit::PIXEL);
  EXPECT_DOUBLE_EQ(without_unit->value, 400.0);
}

TEST(CssWidth, ParsesPercentage)
{
  const auto width = parseCssWidth("50%");
  ASSERT_TRUE(width);
  EXPECT_EQ(width->unit, CssWidth::Unit::PERCENT);
  EXPECT_DOUBLE_EQ(width->value, 50.0);
  EXPECT_DOUBLE_EQ(parseCssWidth("12.5 %")->value, 12.5);
}

TEST(CssWidth, RejectsWhatIsNotAWidth)
{
  for (const char * text :
       {"", "  ", "wide", "px", "%", "-10px", "10em", "10 px px", "1e999px", "nan", "10,5px"}) {
    EXPECT_FALSE(parseCssWidth(text)) << "'" << text << "'";
  }
}

TEST(CssWidth, ResolvesToPixels)
{
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::AUTO, 0.0}, 1200), 0);
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::PIXEL, 400.0}, 1200), 400);
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::PIXEL, 399.6}, 1200), 400);
  // A percentage is of the width of the container.
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::PERCENT, 50.0}, 1200), 600);
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::PERCENT, 100.0}, 1201), 1201);
  // Without the width of the container it follows from the content.
  EXPECT_EQ(resolveCssWidth({CssWidth::Unit::PERCENT, 50.0}, 0), 0);
}
