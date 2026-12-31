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
using System.Collections.Generic;
using System.Linq;
using System.Xml;
#if UNITY_EDITOR
using UnityEditor;
#endif
using UnityEngine;

namespace Mujoco {
[Serializable]
public class SpatialTendonEntry {
  [Tooltip("Only one of site/geom/pulley can be specified at each entry.")]
  public MjSite Site;
  [Tooltip("Only one of site/geom/pulley can be specified at each entry.")]
  public MjGeom WrapGeom;
  [Tooltip("Only used if wrap geom is specified.")]
  public MjSite WrapSideSite;
  [Tooltip("Only one of site/geom/pulley can be specified at each entry.")]
  public float PulleyDivisor;
}

public class MjSpatialTendon : MjBaseTendon {

  private const int _maxGeodesicSegments = 32;
  private const double _minVectorNorm = 1e-12;

  [Tooltip("In meters.")]
  public float RangeLower;
  [Tooltip("In meters.")]
  public float RangeUpper;

  [Tooltip("Tendon radius in meters (default 0.003).")]
  public float Width = 0.003f;

  [Tooltip("Tendon RGBA color.")]
  public Color Rgba = new Color(0.5f, 0.5f, 0.5f, 1.0f);

  [Tooltip("MuJoCo visualization group (0-5).")]
  public int Group = 0;

  public List<SpatialTendonEntry> ViapointsList = new List<SpatialTendonEntry>() {};

  private readonly List<LineRenderer> _branchRenderers = new List<LineRenderer>();
  private unsafe MujocoLib.mjModel_* _model = null;

  protected override void FromMjcf(XmlElement mjcf) {
    foreach (var child in mjcf.Cast<XmlNode>().OfType<XmlElement>()) {
      var viapoint = new SpatialTendonEntry();
      viapoint.Site = child.GetObjectReferenceAttribute<MjSite>("site");
      viapoint.WrapGeom = child.GetObjectReferenceAttribute<MjGeom>("geom");
      viapoint.WrapSideSite = child.GetObjectReferenceAttribute<MjSite>("sidesite");
      viapoint.PulleyDivisor = child.GetFloatAttribute("pulley", defaultValue:
          child.GetFloatAttribute("divisor", defaultValue: 0.0f));
      ViapointsList.Add(viapoint);
    }
    var rangeValues = mjcf.GetFloatArrayAttribute("range", defaultValue: new float[] { 0, 0 });
    Width = mjcf.GetFloatAttribute("width", defaultValue: 0.003f);
    var rgbaValues = mjcf.GetFloatArrayAttribute(
        "rgba", defaultValue: new float[] { 0.5f, 0.5f, 0.5f, 1.0f });
    Rgba = new Color(rgbaValues[0], rgbaValues[1], rgbaValues[2], rgbaValues[3]);
    Group = (int)mjcf.GetFloatAttribute("group", defaultValue: 0.0f);
    RangeLower = rangeValues[0];
    RangeUpper = rangeValues[1];
  }

  protected override XmlElement ToMjcf(XmlDocument doc) {
    if (ViapointsList.Count() < 2) {
      throw new ArgumentOutOfRangeException($"Spatial tendon {name} needs at least 2 sites.");
    }
    if (ViapointsList[0].Site == null) {
      throw new NullReferenceException(
      $"The first entry of a spatial tendon {name} must be a site.");
    }
    if (ViapointsList[ViapointsList.Count - 1].Site == null) {
      throw new NullReferenceException(
      $"The last entry of a spatial tendon {name} must be a site.");
    }
    var mjcf = doc.CreateElement("spatial");
    foreach (SpatialTendonEntry spatialTendonEntry in ViapointsList) {
      XmlElement elementMjcf;
      if (spatialTendonEntry.Site) {
        if (spatialTendonEntry.WrapGeom || spatialTendonEntry.PulleyDivisor != 0) {
          throw new ArgumentException(
          $"Only one of site/wrap geom/pulley {name} is allowed at each entry.");
        }
        elementMjcf = doc.CreateElement("site");
        elementMjcf.SetAttribute("site", spatialTendonEntry.Site.MujocoName);
      } else if (spatialTendonEntry.WrapGeom) {
        if (spatialTendonEntry.PulleyDivisor != 0) {
          throw new ArgumentException(
          $"Only one of site/wrap geom/pulley {name} is allowed at each entry.");
        }
        elementMjcf = doc.CreateElement("geom");
        elementMjcf.SetAttribute("geom", spatialTendonEntry.WrapGeom.MujocoName);
        if (spatialTendonEntry.WrapSideSite) {
          elementMjcf.SetAttribute("sidesite", spatialTendonEntry.WrapSideSite.MujocoName);
        }
      } else {
        if (spatialTendonEntry.PulleyDivisor == 0) {
          throw new ArgumentException(
          $"Exactly one of site/wrap geom/pulley {name} is required at each entry.");
        }
        elementMjcf = doc.CreateElement("pulley");
        elementMjcf.SetAttribute(
            "divisor",
            MjEngineTool.MakeLocaleInvariant($"{spatialTendonEntry.PulleyDivisor}"));
      }
      mjcf.AppendChild(elementMjcf);
    }
    if (RangeLower > RangeUpper) {
      throw new ArgumentException("Lower range value can't be bigger than Higher");
    }
    mjcf.SetAttribute("range", MjEngineTool.MakeLocaleInvariant($"{RangeLower} {RangeUpper}"));
    mjcf.SetAttribute("width", MjEngineTool.MakeLocaleInvariant($"{Width}"));
    mjcf.SetAttribute(
        "rgba",
        MjEngineTool.MakeLocaleInvariant($"{Rgba.r} {Rgba.g} {Rgba.b} {Rgba.a}"));
    if (Group != 0) {
      mjcf.SetAttribute("group", MjEngineTool.MakeLocaleInvariant($"{Group}"));
    }

    return mjcf;
  }

  protected override unsafe void OnBindToRuntime(
      MujocoLib.mjModel_* model, MujocoLib.mjData_* data) {
    base.OnBindToRuntime(model, data);
    _model = model;
    if (GetComponent<LineRenderer>() != null) {
      if (data->ten_wrapnum[MujocoId] == 0) {
        MujocoLib.mj_kinematics(model, data);
        MujocoLib.mj_tendon(model, data);
      }
      UpdateRuntimeLineRenderers(model, data);
    }
  }

  public override unsafe void OnSyncState(MujocoLib.mjData_* data) {
    base.OnSyncState(data);
    if (_model != null && GetComponent<LineRenderer>() != null) {
      UpdateRuntimeLineRenderers(_model, data);
    }
  }

  // Populates attached LineRenderer(s) from ViapointsList transforms prior to simulation start.
  public void UpdateEditModeLineRenderer() {
    var primaryRenderer = GetComponent<LineRenderer>();
    if (primaryRenderer == null) {
      return;
    }

    var branches = new List<List<Vector3>>();
    var currentBranch = new List<Vector3>();
    foreach (var entry in ViapointsList) {
      if (entry.PulleyDivisor != 0) {
        if (currentBranch.Count >= 2) {
          branches.Add(currentBranch);
        }
        currentBranch = new List<Vector3>();
      } else if (entry.Site != null) {
        currentBranch.Add(entry.Site.transform.position);
      } else if (entry.WrapGeom != null) {
        currentBranch.Add(entry.WrapGeom.transform.position);
      }
    }
    if (currentBranch.Count >= 2) {
      branches.Add(currentBranch);
    }

    ApplyBranchesToLineRenderers(primaryRenderer, branches, Width * 2.0f);
  }

  private unsafe void UpdateRuntimeLineRenderers(
      MujocoLib.mjModel_* model, MujocoLib.mjData_* data) {
    var primaryRenderer = GetComponent<LineRenderer>();
    if (primaryRenderer == null) {
      return;
    }

    var wrapStart = data->ten_wrapadr[MujocoId];
    var wrapEnd = wrapStart + data->ten_wrapnum[MujocoId];
    var branches = new List<List<Vector3>>();
    var currentBranch = new List<Vector3>();

    for (var j = wrapStart; j < wrapEnd - 1; ++j) {
      var obj0 = data->wrap_obj[j];
      var obj1 = data->wrap_obj[j + 1];
      if (obj0 == -2 || obj1 == -2) {
        if (currentBranch.Count >= 2) {
          branches.Add(currentBranch);
        }
        currentBranch = new List<Vector3>();
        continue;
      }

      if (currentBranch.Count == 0) {
        currentBranch.Add(MjEngineTool.UnityVector3(data->wrap_xpos + 3 * j));
      }

      if (obj0 >= 0 && obj1 == obj0 && j > wrapStart && j + 2 < wrapEnd) {
        AppendGeodesicArc(model, data, obj0, j, currentBranch);
      } else {
        currentBranch.Add(MjEngineTool.UnityVector3(data->wrap_xpos + 3 * (j + 1)));
      }
    }

    if (currentBranch.Count >= 2) {
      branches.Add(currentBranch);
    }

    var diameter = (float)(2.0 * model->tendon_width[MujocoId]);
    ApplyBranchesToLineRenderers(primaryRenderer, branches, diameter);
  }

  // Ports mjv_geodesic from src/engine/engine_vis_visualize.c for cylinder and sphere wraps.
  private static unsafe void AppendGeodesicArc(
      MujocoLib.mjModel_* model,
      MujocoLib.mjData_* data,
      int geomId,
      int wrapIndex,
      List<Vector3> branch) {
    var radius = model->geom_size[3 * geomId];
    var p1Ptr = data->wrap_xpos + 3 * wrapIndex;
    var p2Ptr = data->wrap_xpos + 3 * (wrapIndex + 1);
    if (radius < _minVectorNorm) {
      branch.Add(MjEngineTool.UnityVector3(p2Ptr));
      return;
    }

    var xpos = data->geom_xpos + 3 * geomId;
    var xmat = data->geom_xmat + 9 * geomId;
    var geomType = model->geom_type[geomId];

    double r1x = p1Ptr[0] - xpos[0], r1y = p1Ptr[1] - xpos[1], r1z = p1Ptr[2] - xpos[2];
    double r2x = p2Ptr[0] - xpos[0], r2y = p2Ptr[1] - xpos[1], r2z = p2Ptr[2] - xpos[2];
    double wx = 0, wy = 0, wz = 0;
    double z1 = 0, z2 = 0;

    if (geomType == (int)MujocoLib.mjtGeom.mjGEOM_CYLINDER) {
      wx = xmat[2];
      wy = xmat[5];
      wz = xmat[8];
      z1 = wx * r1x + wy * r1y + wz * r1z;
      z2 = wx * r2x + wy * r2y + wz * r2z;
      r1x -= z1 * wx;
      r1y -= z1 * wy;
      r1z -= z1 * wz;
      r2x -= z2 * wx;
      r2y -= z2 * wy;
      r2z -= z2 * wz;
    }

    var r1Norm = Math.Sqrt(r1x * r1x + r1y * r1y + r1z * r1z);
    if (r1Norm < _minVectorNorm) {
      branch.Add(MjEngineTool.UnityVector3(p2Ptr));
      return;
    }
    double ux = r1x / r1Norm, uy = r1y / r1Norm, uz = r1z / r1Norm;

    var x1Ptr = data->wrap_xpos + 3 * (wrapIndex - 1);
    var x2Ptr = data->wrap_xpos + 3 * (wrapIndex + 2);
    double t1x = p1Ptr[0] - x1Ptr[0], t1y = p1Ptr[1] - x1Ptr[1], t1z = p1Ptr[2] - x1Ptr[2];
    double t2x = x2Ptr[0] - p2Ptr[0], t2y = x2Ptr[1] - p2Ptr[1], t2z = x2Ptr[2] - p2Ptr[2];

    // n1 = r1 x t1, n2 = r2 x t2, normal = n1 + n2
    double nx = (r1y * t1z - r1z * t1y) + (r2y * t2z - r2z * t2y);
    double ny = (r1z * t1x - r1x * t1z) + (r2z * t2x - r2x * t2z);
    double nz = (r1x * t1y - r1y * t1x) + (r2x * t2y - r2y * t2x);

    if (geomType == (int)MujocoLib.mjtGeom.mjGEOM_CYLINDER) {
      var dot = wx * nx + wy * ny + wz * nz;
      if (Math.Abs(dot) < _minVectorNorm) {
        nx = r1y * r2z - r1z * r2y;
        ny = r1z * r2x - r1x * r2z;
        nz = r1x * r2y - r1y * r2x;
        dot = wx * nx + wy * ny + wz * nz;
      }
      var sign = dot >= 0 ? 1.0 : -1.0;
      nx = sign * wx;
      ny = sign * wy;
      nz = sign * wz;
    } else {
      var nNorm = Math.Sqrt(nx * nx + ny * ny + nz * nz);
      if (nNorm < _minVectorNorm) {
        nx = r1y * r2z - r1z * r2y;
        ny = r1z * r2x - r1x * r2z;
        nz = r1x * r2y - r1y * r2x;
        nNorm = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        if (nNorm < _minVectorNorm) {
          branch.Add(MjEngineTool.UnityVector3(p2Ptr));
          return;
        }
      }
      nx /= nNorm;
      ny /= nNorm;
      nz /= nNorm;
    }

    // v = normalize(normal x u)
    double vx = ny * uz - nz * uy;
    double vy = nz * ux - nx * uz;
    double vz = nx * uy - ny * ux;
    var vNorm = Math.Sqrt(vx * vx + vy * vy + vz * vz);
    if (vNorm < _minVectorNorm) {
      branch.Add(MjEngineTool.UnityVector3(p2Ptr));
      return;
    }
    vx /= vNorm;
    vy /= vNorm;
    vz /= vNorm;

    var angle = Math.Atan2(vx * r2x + vy * r2y + vz * r2z, ux * r2x + uy * r2y + uz * r2z);
    if (angle < -1e-6) {
      angle += 2.0 * Math.PI;
    } else if (angle < 0.0) {
      angle = 0.0;
    }

    var nsegments = Math.Min(
        _maxGeodesicSegments,
        Math.Max(1, (int)Math.Round(_maxGeodesicSegments * angle / Math.PI)));

    var pt = stackalloc double[3];
    for (var k = 1; k < nsegments; ++k) {
      var t = (double)k / nsegments;
      var theta = t * angle;
      var cosTheta = radius * Math.Cos(theta);
      var sinTheta = radius * Math.Sin(theta);
      var zOffset = z1 + t * (z2 - z1);
      pt[0] = xpos[0] + ux * cosTheta + vx * sinTheta + wx * zOffset;
      pt[1] = xpos[1] + uy * cosTheta + vy * sinTheta + wy * zOffset;
      pt[2] = xpos[2] + uz * cosTheta + vz * sinTheta + wz * zOffset;
      branch.Add(MjEngineTool.UnityVector3(pt));
    }

    branch.Add(MjEngineTool.UnityVector3(p2Ptr));
  }

  private void ApplyBranchesToLineRenderers(
      LineRenderer primaryRenderer, List<List<Vector3>> branches, float diameter) {
    primaryRenderer.useWorldSpace = true;
    primaryRenderer.startWidth = diameter;
    primaryRenderer.endWidth = diameter;

    if (branches.Count == 0) {
      primaryRenderer.positionCount = 0;
      for (var b = 0; b < _branchRenderers.Count; ++b) {
        if (_branchRenderers[b] != null) {
          _branchRenderers[b].positionCount = 0;
        }
      }
      return;
    }

    primaryRenderer.positionCount = branches[0].Count;
    primaryRenderer.SetPositions(branches[0].ToArray());

    while (_branchRenderers.Count < branches.Count - 1) {
      var branchIndex = _branchRenderers.Count + 1;
      var childGo = new GameObject($"{name}_branch_{branchIndex}");
      childGo.transform.SetParent(transform, worldPositionStays: false);
      var childLr = childGo.AddComponent<LineRenderer>();
      _branchRenderers.Add(childLr);
    }

    var propBlock = new MaterialPropertyBlock();
    primaryRenderer.GetPropertyBlock(propBlock);

    for (var b = 0; b < _branchRenderers.Count; ++b) {
      var childLr = _branchRenderers[b];
      if (childLr == null) {
        continue;
      }
      var branchIdx = b + 1;
      if (branchIdx < branches.Count) {
        childLr.enabled = primaryRenderer.enabled;
        childLr.useWorldSpace = true;
        childLr.sharedMaterial = primaryRenderer.sharedMaterial;
        childLr.startColor = primaryRenderer.startColor;
        childLr.endColor = primaryRenderer.endColor;
        childLr.startWidth = diameter;
        childLr.endWidth = diameter;
        childLr.numCapVertices = primaryRenderer.numCapVertices;
        childLr.numCornerVertices = primaryRenderer.numCornerVertices;
        childLr.SetPropertyBlock(propBlock);
        childLr.positionCount = branches[branchIdx].Count;
        childLr.SetPositions(branches[branchIdx].ToArray());
      } else {
        childLr.positionCount = 0;
      }
    }
  }

#if UNITY_EDITOR
  public unsafe void OnDrawGizmosSelected() {
    if (Application.isPlaying && MjScene.InstanceExists) {
      // Lifted from src/engine/engine_vis_visualize.c
      var d = MjScene.Instance.Data;
      var m = MjScene.Instance.Model;
      int i = MujocoId;
      double sz;
      for (int j = d->ten_wrapadr[i]; j < d->ten_wrapadr[i] + d->ten_wrapnum[i] - 1; j++) {
        // Skip drawing of pulley (-2):
        if (d->wrap_obj[j] != -2 && d->wrap_obj[j + 1] != -2) {
          // determine width: smaller for segments inside wrapping objects
          if (d->wrap_obj[j] >= 0 && d->wrap_obj[j + 1] >= 0) {
            sz = 0.5 * m->tendon_width[i];
          } else {
            sz = m->tendon_width[i];
          }

          var startPos = MjEngineTool.UnityVector3(d->wrap_xpos + 3 * j);
          var endPos = MjEngineTool.UnityVector3(d->wrap_xpos + 3 * j + 3);

          Handles.color = Color.magenta;
          #if UNITY_2020_2_OR_NEWER
          Handles.DrawLine(startPos, endPos, (float)sz/0.003f);
          #else
          Handles.DrawLine(startPos, endPos);
          #endif
        }
      }
    }
  }
#endif
}
}
