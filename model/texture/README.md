# Procedural textures

Three small models demonstrating multi-stop Oklab color ramps (`colors`, `stops`) and iso-value contour lines (`mark="contour"`) on `builtin="gradient"` textures across 2D, cube, and skybox types, with no external image assets.

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/texture/cube_ramps.xml" title="Open cube_ramps.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/texture/cube_ramps.png" width="49%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/texture/skybox_sunset.xml" title="Open skybox_sunset.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/texture/skybox_sunset.png" width="49%"></a>
</p>
<p>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/texture/color_ramps.xml" title="Open color_ramps.xml in live.mujoco.org">
    <picture>
      <source media="(prefers-color-scheme: dark)" srcset="https://www.gstatic.com/mujoco/model/texture/color_ramps_dark.png">
      <img src="https://www.gstatic.com/mujoco/model/texture/color_ramps_light.png" width="99%">
    </picture>
  </a>
</p>

Click an image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

| Model | Texture type | Features shown |
| --- | --- | --- |
| [`cube_ramps.xml`](cube_ramps.xml) | `cube` | 5-stop Oklab ramp with white `mark="contour"` vs. repeated-stop hard latitude bands |
| [`skybox_sunset.xml`](skybox_sunset.xml) | `skybox` | 6-stop sunset gradient with stops clustered near the horizon (`t = 0.5`), reused as an IBL |
| [`color_ramps.xml`](color_ramps.xml) | `2d` | 1D strips (`width="512" height="1"`, `texrepeat="0.5 1"`): legacy sRGB vs. Oklab `red -> green`, hypsometric stops, and repeated-stop bands |

## Notes

* **Color space:** `colors` treats RGB triples as linear unless `colorspace="sRGB"` is set. `cube_ramps.xml` uses the default linear space so Filament and the classic OpenGL renderer match closely; `color_ramps.xml` sets `colorspace="sRGB"` to illustrate the midpoint darkening of legacy linear-in-sRGB interpolation on complementary colors, and `skybox_sunset.xml` uses `colorspace="sRGB"` for perceptual sky stops.
* **Cube-map orientation:** Procedural `cube` gradients run along local `+Y` (skyboxes are rotated automatically by 90° around `+X`, regular geoms are not), so the spheres in `cube_ramps.xml` are rotated ~90° around `+X` plus a small axial tilt.
* **Sigmoid spacing:** `builtin="gradient"` maps radial distance through MuJoCo's built-in sigmoid, so the outer bands of `[0, 0.25, 0.5, 0.75, 1]` are wider than the inner ones. The preview for `color_ramps.xml` adds labels and inverse-sigmoid tick marks around the four rendered strips.
