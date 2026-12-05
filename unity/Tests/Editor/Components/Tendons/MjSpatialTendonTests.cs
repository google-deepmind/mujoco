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
using System.Collections;
using System.Collections.Generic;
using System.Xml;
using NUnit.Framework;
using UnityEngine;

namespace Mujoco {
  [TestFixture]
  public class MjSpatialTendonTests {
    private MjSite _site1;
    private MjSite _site2;
    private MjSpatialTendon _tendon;
    private XmlDocument _doc;

    [SetUp]
    public void SetUp() {
      _site1 = new GameObject("site1").AddComponent<MjSite>();
      _site2 = new GameObject("site2").AddComponent<MjSite>();
      _tendon = new GameObject("tendon").AddComponent<MjSpatialTendon>();
      _doc = new XmlDocument();
    }

    [TearDown]
    public void TearDown() {
      UnityEngine.Object.DestroyImmediate(_tendon.gameObject);
      UnityEngine.Object.DestroyImmediate(_site1.gameObject);
      UnityEngine.Object.DestroyImmediate(_site2.gameObject);
      UnityEngine.Object.DestroyImmediate(MjScene.Instance);
    }

    [Test]
    public void ParseAllSettings() {
      _doc.LoadXml("<spatial>" + "<site site='site1'/>" +
                   "<site site='site2'/>" + "</spatial>");
      _tendon.ParseMjcf(_doc.GetElementsByTagName("spatial")[0] as XmlElement);
      Assert.That(_tendon.SpringLengthLower, Is.EqualTo(-1.0f));
      Assert.That(_tendon.SpringLengthUpper, Is.EqualTo(-1.0f));
      Assert.That(_tendon.ViapointsList.Count, Is.EqualTo(2));
      Assert.That(_tendon.ViapointsList[0].Site, Is.EqualTo(_site1));
      Assert.That(_tendon.ViapointsList[1].Site, Is.EqualTo(_site2));
    }

    [Test]
    public void ParseSingleElementSpringLength() {
      _doc.LoadXml("<spatial springlength='0.5'>" + "<site site='site1'/>" +
                   "<site site='site2'/>" + "</spatial>");
      _tendon.ParseMjcf(_doc.GetElementsByTagName("spatial")[0] as XmlElement);
      Assert.That(_tendon.SpringLengthLower, Is.EqualTo(0.5f));
      Assert.That(_tendon.SpringLengthUpper, Is.EqualTo(0.5f));
    }

    [Test]
    public void ParseTwoElementSpringLength() {
      _doc.LoadXml("<spatial springlength='0.1 0.5'>" + "<site site='site1'/>" +
                   "<site site='site2'/>" + "</spatial>");
      _tendon.ParseMjcf(_doc.GetElementsByTagName("spatial")[0] as XmlElement);
      Assert.That(_tendon.SpringLengthLower, Is.EqualTo(0.1f));
      Assert.That(_tendon.SpringLengthUpper, Is.EqualTo(0.5f));
    }

    [Test]
    public void ParseInvalidSpringLengthThrows() {
      _doc.LoadXml("<spatial springlength='0.1 0.5 1.0'>" + "<site site='site1'/>" +
                   "<site site='site2'/>" + "</spatial>");
      var element = _doc.GetElementsByTagName("spatial")[0] as XmlElement;
      Assert.That(() => { _tendon.ParseMjcf(element); }, Throws.TypeOf<ArgumentException>());
    }

    [Test]
    public void GenerateMjcfWithSpringLength() {
      _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site1 });
      _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site2 });
      _tendon.SpringLengthLower = 0.1f;
      _tendon.SpringLengthUpper = 0.5f;
      var element = _tendon.GenerateMjcf("test_tendon", _doc);
      Assert.That(element.GetAttribute("springlength"), Is.EqualTo("0.1 0.5"));
    }

    [Test]
    public void GenerateMjcfWithInvalidSpringLengthThrows() {
      _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site1 });
      _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site2 });
      _tendon.SpringLengthLower = 0.5f;
      _tendon.SpringLengthUpper = 0.1f;
      Assert.That(() => { _tendon.GenerateMjcf("test_tendon", _doc); }, Throws.TypeOf<ArgumentException>());
    }

    [Test]
    public void ParseAndGenerateRgbaAndGroup() {
      _doc.LoadXml(
          "<spatial rgba='0 0.1 1 0.8' width='0.005' group='2'>" +
          "<site site='site1'/><site site='site2'/></spatial>");
      _tendon.ParseMjcf(_doc.GetElementsByTagName("spatial")[0] as XmlElement);
      Assert.That(_tendon.Rgba.r, Is.EqualTo(0.0f).Within(1e-5f));
      Assert.That(_tendon.Rgba.g, Is.EqualTo(0.1f).Within(1e-5f));
      Assert.That(_tendon.Rgba.b, Is.EqualTo(1.0f).Within(1e-5f));
      Assert.That(_tendon.Rgba.a, Is.EqualTo(0.8f).Within(1e-5f));
      Assert.That(_tendon.Width, Is.EqualTo(0.005f).Within(1e-5f));
      Assert.That(_tendon.Group, Is.EqualTo(2));

      var exportDoc = new XmlDocument();
      _site1.GenerateMjcf("s1", exportDoc);
      _site2.GenerateMjcf("s2", exportDoc);
      var exported = _tendon.GenerateMjcf("test_tendon", exportDoc);
      Assert.That(exported.GetAttribute("rgba"), Is.EqualTo("0 0.1 1 0.8"));
      Assert.That(exported.GetAttribute("width"), Is.EqualTo("0.005"));
      Assert.That(exported.GetAttribute("group"), Is.EqualTo("2"));
    }

    [Test]
    public void RuntimeLineRendererInterpolatesCylinderWrapAndSplitsPulleys() {
      var cylGo = new GameObject("wrap_cyl");
      var cylGeom = cylGo.AddComponent<MjGeom>();
      cylGeom.ShapeType = MjShapeComponent.ShapeTypes.Cylinder;
      cylGeom.Cylinder.Radius = 0.2f;
      cylGeom.Cylinder.HalfHeight = 0.5f;
      cylGo.transform.position = Vector3.zero;

      _site1.transform.position = new Vector3(-0.5f, 0.0f, 0.3f);
      _site2.transform.position = new Vector3(0.5f, 0.0f, 0.3f);
      var siteSide = new GameObject("side_site").AddComponent<MjSite>();
      siteSide.transform.position = new Vector3(0.0f, 0.0f, -0.5f);
      var site3 = new GameObject("site3").AddComponent<MjSite>();
      site3.transform.position = new Vector3(0.0f, 1.0f, 0.0f);
      var site4 = new GameObject("site4").AddComponent<MjSite>();
      site4.transform.position = new Vector3(1.0f, 1.0f, 0.0f);

      try {
        _tendon.Width = 0.005f;
        _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site1 });
        _tendon.ViapointsList.Add(
            new SpatialTendonEntry { WrapGeom = cylGeom, WrapSideSite = siteSide });
        _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = _site2 });
        _tendon.ViapointsList.Add(new SpatialTendonEntry { PulleyDivisor = 2.0f });
        _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = site3 });
        _tendon.ViapointsList.Add(new SpatialTendonEntry { Site = site4 });

        var lr = _tendon.gameObject.AddComponent<LineRenderer>();
        var scene = MjScene.Instance;
        scene.CreateScene();

        // Branch 0 wraps around the cylinder with interior geodesic arc vertices.
        Assert.That(lr.positionCount, Is.GreaterThan(4));
        Assert.That(lr.startWidth, Is.EqualTo(0.01f).Within(1e-5f));
        var midPoint = lr.GetPosition(lr.positionCount / 2);
        var radialDistXZ = new Vector2(midPoint.x, midPoint.z).magnitude;
        Assert.That(radialDistXZ, Is.EqualTo(0.2f).Within(1e-3f));

        // Branch 1 after the pulley renders on a child LineRenderer from site3 to site4.
        var allRenderers = _tendon.GetComponentsInChildren<LineRenderer>();
        Assert.That(allRenderers.Length, Is.EqualTo(2));
        Assert.That(allRenderers[1].positionCount, Is.EqualTo(2));
        Assert.That(
            Vector3.Distance(allRenderers[1].GetPosition(0), site3.transform.position),
            Is.LessThan(1e-4f));
        Assert.That(
            Vector3.Distance(allRenderers[1].GetPosition(1), site4.transform.position),
            Is.LessThan(1e-4f));
      } finally {
        UnityEngine.Object.DestroyImmediate(site4.gameObject);
        UnityEngine.Object.DestroyImmediate(site3.gameObject);
        UnityEngine.Object.DestroyImmediate(siteSide.gameObject);
        UnityEngine.Object.DestroyImmediate(cylGo);
      }
    }
  }
}
