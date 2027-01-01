// Copyright 2026 DeepMind Technologies Limited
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

using NUnit.Framework;
using UnityEngine;

namespace Mujoco {

[TestFixture]
public class MjGeomEditorTests {
  private MjGeom _geom;

  [SetUp]
  public void SetUp() {
    _geom = new GameObject("geom", typeof(MjGeom)).GetComponent<MjGeom>();
  }

  [TearDown]
  public void TearDown() {
    UnityEngine.Object.DestroyImmediate(_geom.gameObject);
    if (MjScene.InstanceExists) {
      UnityEngine.Object.DestroyImmediate(MjScene.Instance.gameObject);
    }
  }

  [Test]
  public void AddedMeshRendererUsesTheLitShaderOfTheActivePipeline() {
    MjGeomEditor.AddMeshComponents(_geom);
    Assert.That(_geom.GetComponent<MjMeshFilter>(), Is.Not.Null);
    var renderer = _geom.GetComponent<MeshRenderer>();
    Assert.That(renderer, Is.Not.Null);
    Assert.That(renderer.sharedMaterial, Is.Not.Null);
    Assert.That(renderer.sharedMaterial.shader, Is.EqualTo(MjcfImporter.GetLitShader()));
  }

  [Test]
  public void AddMeshComponentsIsIdempotentAndIgnoresNull() {
    Assert.DoesNotThrow(() => MjGeomEditor.AddMeshComponents((MjGeom)null));
    MjGeomEditor.AddMeshComponents(_geom);
    Assert.DoesNotThrow(() => MjGeomEditor.AddMeshComponents(_geom));
    Assert.That(_geom.GetComponents<MjMeshFilter>().Length, Is.EqualTo(1));
    Assert.That(_geom.GetComponents<MeshRenderer>().Length, Is.EqualTo(1));
  }
}
}
