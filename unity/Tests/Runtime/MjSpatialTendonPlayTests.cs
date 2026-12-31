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

#if UNITY_EDITOR

using System.Collections;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;

namespace Mujoco {

[TestFixture]
public class MjSpatialTendonPlayTests {
  private GameObject _root;

  [TearDown]
  public void TearDown() {
    if (_root != null) {
      Object.DestroyImmediate(_root);
    }
    if (MjScene.InstanceExists) {
      Object.DestroyImmediate(MjScene.Instance.gameObject);
    }
  }

  [UnityTest]
  public IEnumerator SpatialTendonLineRendererTracksMovingSlideSite() {
    const string xml = @"
      <mujoco>
        <option gravity='0 0 -9.81' timestep='0.01'/>
        <worldbody>
          <site name='anchor' pos='0 0 1'/>
          <body name='slider_body' pos='0 0 0.5'>
            <joint name='slider_joint' type='slide' axis='0 0 1'/>
            <geom type='sphere' size='0.05' mass='1'/>
            <site name='moving_site' pos='0 0 0'/>
          </body>
        </worldbody>
        <tendon>
          <spatial name='slider1' rgba='0 0.1 1 1' width='0.005'>
            <site site='anchor'/>
            <site site='moving_site'/>
          </spatial>
        </tendon>
      </mujoco>";

    var importer = new MjcfImporter();
    _root = importer.ImportString(xml, "SpatialTendonPlayTest");
    var tendon = _root.GetComponentInChildren<MjSpatialTendon>();
    var lineRenderer = tendon.GetComponent<LineRenderer>();
    var movingSite = GameObject.Find("moving_site").GetComponent<MjSite>();

    MjScene.Instance.CreateScene();
    var initialEndY = lineRenderer.GetPosition(1).y;
    Assert.That(initialEndY, Is.EqualTo(0.5f).Within(1e-4f));

    yield return new WaitForFixedUpdate();
    yield return new WaitForFixedUpdate();

    var updatedEndPos = lineRenderer.GetPosition(1);
    Assert.That(updatedEndPos.y, Is.LessThan(initialEndY - 1e-4f));
    Assert.That(Vector3.Distance(updatedEndPos, movingSite.transform.position), Is.LessThan(1e-4f));
  }
}
}

#endif
