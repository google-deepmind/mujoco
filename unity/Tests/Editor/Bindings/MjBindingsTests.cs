// Copyright 2019 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

using System;
using System.Runtime.InteropServices;
using NUnit.Framework;

namespace Mujoco {
[TestFixture]
public class MjBindingsTests {

  [Test]
  public unsafe void MjId2NameReturnsManagedStringsWithoutCorruptingModelNames() {
    const string xml = @"<mujoco>
      <worldbody>
        <body name='torso'>
          <geom name='torso_geom' size='0.1'/>
          <body pos='0 0 1'>
            <geom size='0.1'/>
          </body>
        </body>
      </worldbody>
    </mujoco>";

    var model = MjEngineTool.LoadModelFromString(xml);
    try {
      Assert.That(
          MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_BODY, 0),
          Is.EqualTo("world"));
      Assert.That(
          MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_BODY, 1),
          Is.EqualTo("torso"));
      // Repeat lookup to confirm the native name buffer was not freed by P/Invoke marshaling.
      Assert.That(
          MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_BODY, 1),
          Is.EqualTo("torso"));
      Assert.That(
          MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_GEOM, 0),
          Is.EqualTo("torso_geom"));
      // Also verify direct sbyte* name table indexing matches MjId2Name.
      Assert.That(
          new string(model->names + model->name_bodyadr[1]),
          Is.EqualTo("torso"));
      // Unnamed body and out-of-range id both return null.
      Assert.That(MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_BODY, 2), Is.Null);
      Assert.That(MjEngineTool.MjId2Name(model, MujocoLib.mjtObj.mjOBJ_BODY, 99), Is.Null);
    } finally {
      MujocoLib.mj_deleteModel(model);
    }
  }

  [Test]
  public unsafe void MjuiThemeSpacingAndColorReturnStructsByValue() {
    var spacing0 = MujocoLib.mjui_themeSpacing(0);
    var spacing1 = MujocoLib.mjui_themeSpacing(1);
    Assert.That(spacing0.total, Is.GreaterThan(0));
    Assert.That(spacing1.total, Is.GreaterThan(spacing0.total));
    Assert.That(spacing0.itemside, Is.GreaterThan(0));

    var color0 = MujocoLib.mjui_themeColor(0);
    Assert.That(color0.master[0], Is.InRange(0.0f, 1.0f));
    Assert.That(color0.master[1], Is.InRange(0.0f, 1.0f));
    Assert.That(color0.master[2], Is.InRange(0.0f, 1.0f));

    // Verify mjUI_ loads under Mono's 1 MB value-type limit and accepts theme structs.
    var ui = default(MujocoLib.mjUI_);
    ui.spacing = spacing0;
    ui.color = color0;
    Assert.That(ui.spacing.total, Is.EqualTo(spacing0.total));
  }

  [Test]
  public unsafe void CharArrayAndUnionStructLayoutsMatchNativeAbi() {
    // Fixed char[N] buffers must be 1-byte aligned sbyte[N], not 2-byte UTF-16 char[N].
    Assert.That(
        (int)Marshal.OffsetOf<MujocoLib.mjvGeom_>(nameof(MujocoLib.mjvGeom_.label)) -
        (int)Marshal.OffsetOf<MujocoLib.mjvGeom_>(nameof(MujocoLib.mjvGeom_.castshadow)),
        Is.EqualTo(1));
    Assert.That(
        (int)Marshal.OffsetOf<MujocoLib.mjvGeom_>(nameof(MujocoLib.mjvGeom_.camdist)) -
        (int)Marshal.OffsetOf<MujocoLib.mjvGeom_>(nameof(MujocoLib.mjvGeom_.label)),
        Is.EqualTo(103));
    Assert.That(
        (int)Marshal.OffsetOf<MujocoLib.mjsCompiler_>(nameof(MujocoLib.mjsCompiler_.discardvisual)) -
        (int)Marshal.OffsetOf<MujocoLib.mjsCompiler_>(nameof(MujocoLib.mjsCompiler_.eulerseq)),
        Is.EqualTo(3));
    Assert.That(
        (int)Marshal.OffsetOf<MujocoLib.mjuiDef_>(nameof(MujocoLib.mjuiDef_.otherint)) -
        (int)Marshal.OffsetOf<MujocoLib.mjuiDef_>(nameof(MujocoLib.mjuiDef_.other)),
        Is.EqualTo(MujocoLib.mjMAXUITEXT));

    // Exercise native mjv_initGeom and mjv_defaultFigure against managed structs to verify ABI.
    var geom = default(MujocoLib.mjvGeom_);
    var size = stackalloc double[3] { 0.5, 0.5, 0.5 };
    var pos = stackalloc double[3] { 1.0, 2.0, 3.0 };
    var mat = stackalloc double[9] { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    var rgba = stackalloc float[4] { 0.2f, 0.4f, 0.6f, 0.5f };
    MujocoLib.mjv_initGeom(
        &geom, (int)MujocoLib.mjtGeom.mjGEOM_BOX, size, pos, mat, rgba);
    Assert.That(new string(geom.label), Is.EqualTo(string.Empty));
    Assert.That(geom.rgba[3], Is.EqualTo(0.5f).Within(1e-6f));

    var figPtr = (MujocoLib.mjvFigure_*)Marshal.AllocHGlobal(sizeof(MujocoLib.mjvFigure_));
    try {
      MujocoLib.mjv_defaultFigure(figPtr);
      Assert.That(figPtr->flg_legend, Is.EqualTo(1));
      Assert.That(new string(figPtr->xformat), Is.EqualTo("%.0f"));
      Assert.That(figPtr->linepnt[0], Is.EqualTo(0));
    } finally {
      Marshal.FreeHGlobal((IntPtr)figPtr);
    }
  }
}
}
