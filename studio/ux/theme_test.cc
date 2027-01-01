// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "studio/ux/theme.h"

#include <optional>

#include "testing/base/public/gunit.h"
#include <imgui.h>

namespace mujoco::studio {
namespace {

TEST(ThemeTest, ThemeKeyAndParseThemeRoundTrip) {
  for (GuiTheme theme : {GuiTheme::kLight, GuiTheme::kDark, GuiTheme::kClassic}) {
    EXPECT_EQ(ParseTheme(ThemeKey(theme)), theme);
  }
  EXPECT_STREQ(ThemeKey(GuiTheme::kLight), "light");
  EXPECT_STREQ(ThemeKey(GuiTheme::kDark), "dark");
  EXPECT_STREQ(ThemeKey(GuiTheme::kClassic), "classic");
  EXPECT_STREQ(ThemeName(GuiTheme::kLight), "Light");
  EXPECT_STREQ(ThemeName(GuiTheme::kDark), "Dark");
  EXPECT_STREQ(ThemeName(GuiTheme::kClassic), "Classic");
}

TEST(ThemeTest, ParseThemeRejectsUnknownKeys) {
  EXPECT_EQ(ParseTheme(""), std::nullopt);
  EXPECT_EQ(ParseTheme("Dark"), std::nullopt);
  EXPECT_EQ(ParseTheme("unknown"), std::nullopt);
}

TEST(ThemeTest, HasLightBackgroundAndButtonColorsAdaptToTheme) {
  EXPECT_FLOAT_EQ(RelativeLuminance(ImVec4(0.0f, 0.0f, 0.0f, 1.0f)), 0.0f);
  EXPECT_FLOAT_EQ(RelativeLuminance(ImVec4(1.0f, 1.0f, 1.0f, 1.0f)), 1.0f);
  EXPECT_NEAR(RelativeLuminance(ImVec4(0.5f, 0.5f, 0.5f, 1.0f)), 0.214f, 0.001f);

  ImGui::SetCurrentContext(nullptr);
  EXPECT_FALSE(HasLightBackground());

  ImGuiContext* ctx = ImGui::CreateContext();
  ImGui::SetCurrentContext(ctx);

  SetupTheme(GuiTheme::kDark);
  EXPECT_FALSE(HasLightBackground());
  const ButtonColors dark_pos = PositiveButtonColors();
  const ButtonColors dark_dest = DestructiveButtonColors();
  EXPECT_GT(dark_pos.text.y, dark_pos.text.x);
  EXPECT_GT(dark_dest.text.x, dark_dest.text.y);

  SetupTheme(GuiTheme::kLight);
  EXPECT_TRUE(HasLightBackground());
  const ButtonColors light_pos = PositiveButtonColors();
  const ButtonColors light_dest = DestructiveButtonColors();
  EXPECT_LT(light_pos.text.y, dark_pos.text.y);
  EXPECT_LT(light_dest.text.x, dark_dest.text.x);

  SetupTheme(GuiTheme::kClassic);
  EXPECT_FALSE(HasLightBackground());

  ImGui::DestroyContext(ctx);
}

}  // namespace
}  // namespace mujoco::studio
