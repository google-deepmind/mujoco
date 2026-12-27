// Copyright 2026 DeepMind Technologies Limited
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

#include "studio/ux/icons.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <imgui.h>
#include <imgui_internal.h>
#include "studio/ux/imgui_widgets.h"

namespace mujoco::studio {
namespace {

// Stroke width, in units of the 24x24 icon box.
constexpr float kStrokeWidth = 1.75f;
constexpr int kCircleSegments = 24;
constexpr int kArcSegments = 8;

ImU32 WithAlpha(ImU32 color, float opacity) {
  ImVec4 c = ImGui::ColorConvertU32ToFloat4(color);
  c.w *= opacity;
  return ImGui::ColorConvertFloat4ToU32(c);
}

}  // namespace

void DrawIcon(ImDrawList* draw_list, Icon icon, const ImVec2& pos, float size, ImU32 color) {
  if (draw_list == nullptr || size <= 0.0f || (color & IM_COL32_A_MASK) == 0) {
    return;
  }
  const ImVec2 fb = ImGui::GetIO().DisplayFramebufferScale;
  const float fb_scale = std::max(1.0f, std::min(fb.x, fb.y));
  const float scale = size / 24.0f;
  // Snap stroke width to whole physical pixels (ImGui clamps logical thickness
  // to at least 1.0f) and align icon center (12, 12) so centered strokes stay
  // crisp and symmetric.
  const float thickness =
      std::max(1.0f, std::round(std::max(1.0f, kStrokeWidth * scale * fb_scale)) / fb_scale);
  const int thickness_px = static_cast<int>(std::lround(thickness * fb_scale));
  const float center_align = (thickness_px % 2 == 1) ? 0.5f : 0.0f;
  auto snap = [&](float coord) {
    const float center_px = (coord + 12.0f * scale) * fb_scale;
    return coord + (std::round(center_px - center_align) + center_align - center_px) / fb_scale;
  };
  const ImVec2 origin(snap(pos.x), snap(pos.y));
  auto pt = [&](float x, float y) { return ImVec2(origin.x + x * scale, origin.y + y * scale); };

  // ImGui leaves _FringeScale at 1 logical pixel, which widens AA fringes over
  // multiple physical pixels on HiDPI framebuffers (e.g. Retina and WebViewer).
  const float saved_fringe_scale = draw_list->_FringeScale;
  draw_list->_FringeScale = 1.0f / fb_scale;

  auto cap = [&](ImVec2 p, ImU32 c) {
    // Skip round caps on translucent strokes (double-blended dots) and 1 px
    // strokes (soft 0.5 px halo).
    if (thickness_px >= 2 && (c & IM_COL32_A_MASK) == IM_COL32_A_MASK) {
      draw_list->AddCircleFilled(p, thickness * 0.5f, c, kArcSegments);
    }
  };
  // Use Path* rather than AddLine/AddRect so strokes stay on exact unshifted
  // coordinates instead of taking ImGui's internal 0.5 px inset/offset.
  auto line = [&](float x0, float y0, float x1, float y1, ImU32 c) {
    const ImVec2 a = pt(x0, y0);
    const ImVec2 b = pt(x1, y1);
    draw_list->PathLineTo(a);
    draw_list->PathLineTo(b);
    draw_list->PathStroke(c, thickness, ImDrawFlags_None);
    cap(a, c);
    cap(b, c);
  };
  auto rect = [&](float x0, float y0, float x1, float y1, ImU32 c) {
    draw_list->PathRect(pt(x0, y0), pt(x1, y1));
    draw_list->PathStroke(c, thickness, ImDrawFlags_Closed);
  };
  auto circle = [&](float cx, float cy, float r, ImU32 c) {
    // AddCircle subtracts 0.5f from radius; offset to keep centerline exact.
    draw_list->AddCircle(pt(cx, cy), r * scale + 0.5f, c, kCircleSegments, thickness);
  };
  auto disc = [&](float cx, float cy, float r, ImU32 c) {
    draw_list->AddCircleFilled(pt(cx, cy), r * scale, c, kCircleSegments);
  };
  auto chevron = [&](float y_end, float y_mid) {
    const ImVec2 a = pt(6.0f, y_end);
    const ImVec2 b = pt(12.0f, y_mid);
    const ImVec2 c = pt(18.0f, y_end);
    draw_list->PathLineTo(a);
    draw_list->PathLineTo(b);
    draw_list->PathLineTo(c);
    draw_list->PathStroke(color, thickness, ImDrawFlags_None);
    cap(a, color);
    cap(c, color);
  };

  switch (icon) {
    case Icon::kAlign:
      circle(12.0f, 12.0f, 7.0f, color);
      line(12.0f, 1.5f, 12.0f, 7.0f, color);
      line(12.0f, 17.0f, 12.0f, 22.5f, color);
      line(1.5f, 12.0f, 7.0f, 12.0f, color);
      line(17.0f, 12.0f, 22.5f, 12.0f, color);
      disc(12.0f, 12.0f, 2.4f, color);
      break;
    case Icon::kContactPoints:
      line(2.5f, 18.0f, 21.5f, 18.0f, WithAlpha(color, 0.55f));
      circle(12.0f, 10.5f, 6.0f, color);
      disc(12.0f, 17.5f, 2.2f, color);
      break;
    case Icon::kContactForces:
      line(2.5f, 21.0f, 21.5f, 21.0f, WithAlpha(color, 0.55f));
      line(12.0f, 20.5f, 12.0f, 8.0f, color);
      draw_list->AddTriangleFilled(pt(12.0f, 2.5f), pt(16.5f, 8.5f), pt(7.5f, 8.5f), color);
      disc(12.0f, 21.0f, 1.8f, color);
      break;
    case Icon::kJoints:
      line(3.5f, 20.5f, 10.2f, 13.8f, color);
      circle(12.0f, 12.0f, 2.5f, color);
      line(14.4f, 11.3f, 21.0f, 9.0f, color);
      // Rotation arc spanning roughly (5.6, 11) to (11, 5.6) around the hinge.
      draw_list->PathArcTo(pt(12.0f, 12.0f), 6.5f * scale, -2.984f, -1.728f, kArcSegments);
      draw_list->PathStroke(WithAlpha(color, 0.6f), thickness, ImDrawFlags_None);
      break;
    case Icon::kConvexHull: {
      // Convex, clockwise hexagon (+Y down) so the fill gets an outward AA fringe.
      const ImVec2 hull[] = {
          pt(7.5f, 3.0f),   pt(16.5f, 4.5f), pt(21.0f, 12.0f),
          pt(15.0f, 21.0f), pt(6.0f, 18.0f), pt(3.0f, 10.5f),
      };
      const int hull_size = static_cast<int>(std::size(hull));
      draw_list->AddConvexPolyFilled(hull, hull_size, WithAlpha(color, 0.18f));
      disc(11.5f, 11.5f, 3.6f, WithAlpha(color, 0.55f));
      draw_list->AddPolyline(hull, hull_size, color, thickness, ImDrawFlags_Closed);
      break;
    }
    case Icon::kCenterOfMass: {
      // Clockwise winding (+Y down) so PathFillConvex emits an outward AA fringe.
      auto wedge = [&](float a_min, float a_max) {
        draw_list->PathLineTo(pt(12.0f, 12.0f));
        draw_list->PathArcTo(pt(12.0f, 12.0f), 8.0f * scale, a_min, a_max, kArcSegments);
        draw_list->PathFillConvex(color);
      };
      wedge(IM_PI, 1.5f * IM_PI);
      wedge(0.0f, 0.5f * IM_PI);
      circle(12.0f, 12.0f, 8.0f, color);
      break;
    }
    case Icon::kTransparent: {
      const ImU32 fill = WithAlpha(color, 0.3f);
      disc(9.0f, 12.0f, 6.0f, fill);
      disc(15.0f, 12.0f, 6.0f, fill);
      circle(9.0f, 12.0f, 6.0f, color);
      circle(15.0f, 12.0f, 6.0f, color);
      break;
    }
    case Icon::kWireframe: {
      // Coordinates sit on multiples of 3 so edges align cleanly at 16 px (2/3 scale).
      const ImU32 back = WithAlpha(color, 0.5f);
      rect(9.0f, 3.0f, 21.0f, 15.0f, back);
      line(3.0f, 9.0f, 9.0f, 3.0f, back);
      line(15.0f, 9.0f, 21.0f, 3.0f, back);
      line(15.0f, 21.0f, 21.0f, 15.0f, back);
      line(3.0f, 21.0f, 9.0f, 15.0f, back);
      rect(3.0f, 9.0f, 15.0f, 21.0f, color);
      break;
    }
    case Icon::kWireframeOverlay: {
      // Same oblique cube as kWireframe, with shaded faces and no hidden edges;
      // clockwise quads (+Y down) so fills get an outward AA fringe.
      draw_list->AddQuadFilled(pt(3.0f, 9.0f), pt(9.0f, 3.0f), pt(21.0f, 3.0f), pt(15.0f, 9.0f),
                               WithAlpha(color, 0.46f));
      draw_list->AddQuadFilled(pt(15.0f, 9.0f), pt(21.0f, 3.0f), pt(21.0f, 15.0f), pt(15.0f, 21.0f),
                               WithAlpha(color, 0.16f));
      draw_list->AddRectFilled(pt(3.0f, 9.0f), pt(15.0f, 21.0f), WithAlpha(color, 0.28f));
      const ImVec2 outline[] = {
          pt(3.0f, 9.0f), pt(9.0f, 3.0f), pt(21.0f, 3.0f), pt(21.0f, 15.0f), pt(15.0f, 21.0f),
      };
      draw_list->AddPolyline(outline, static_cast<int>(std::size(outline)), color, thickness);
      line(15.0f, 9.0f, 21.0f, 3.0f, color);
      rect(3.0f, 9.0f, 15.0f, 21.0f, color);
      line(3.0f, 9.0f, 15.0f, 21.0f, WithAlpha(color, 0.9f));
      break;
    }
    case Icon::kChevronDown:
      chevron(9.0f, 15.0f);
      break;
    case Icon::kChevronUp:
      chevron(15.0f, 9.0f);
      break;
  }

  draw_list->_FringeScale = saved_fringe_scale;
}

bool IconToggle(const char* id, Icon icon, bool* on, float size) {
  if (size <= 0.0f) {
    size = ImGui::GetFrameHeight();
  }
  const bool active = *on;
  const bool clicked = ImGui_IconToggle(id, on, ImVec2(size, size));
  const ImGuiStyle& style = ImGui::GetStyle();
  const ImVec2 min = ImGui::GetItemRectMin();
  const float icon_size = std::round(size * 0.66f);
  const float inset = std::round((size - icon_size) * 0.5f);
  // Blend toward TextDisabled rather than lowering alpha so inactive icons stay
  // crisp and opaque (avoiding double-blended overlaps and round caps).
  const ImVec4 icon_color =
      active ? style.Colors[ImGuiCol_Text]
             : ImLerp(style.Colors[ImGuiCol_TextDisabled], style.Colors[ImGuiCol_Text], 0.5f);
  DrawIcon(ImGui::GetWindowDrawList(), icon, ImVec2(min.x + inset, min.y + inset), icon_size,
           ImGui::GetColorU32(icon_color));
  return clicked;
}

}  // namespace mujoco::studio
