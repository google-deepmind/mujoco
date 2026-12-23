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
using System.Xml;
using NUnit.Framework;
using UnityEngine;

namespace Mujoco {
[TestFixture]
public class MjUserSensorTests {

  private MjUserSensor _sensor;
  private MjSite _site;
  private XmlDocument _doc;

  [SetUp]
  public void SetUp() {
    _sensor = new GameObject("user_sensor").AddComponent<MjUserSensor>();
    _site = new GameObject("sensor_site").AddComponent<MjSite>();
    _doc = new XmlDocument();
  }

  [TearDown]
  public void TearDown() {
    UnityEngine.Object.DestroyImmediate(_sensor.gameObject);
    UnityEngine.Object.DestroyImmediate(_site.gameObject);
    if (MjScene.InstanceExists) {
      UnityEngine.Object.DestroyImmediate(MjScene.Instance.gameObject);
    }
  }

  private XmlElement Parse(string mjcfString, string tag) {
    _doc.LoadXml(mjcfString);
    var elementList = _doc.GetElementsByTagName(tag);
    return elementList[0] as XmlElement;
  }

  [Test]
  public void GenerateZeroDimensionThrowsException() {
    _sensor.Dimension = 0;
    Assert.That(
        () => { _sensor.GenerateMjcf("test_user", _doc); },
        Throws.TypeOf<MissingFieldException>());
  }

  [Test]
  public void GenerateAndParseUserSensorAttributes() {
    var mjcfString =
        "<sensors><user name=\"u0\" dim=\"3\" datatype=\"axis\" needstage=\"vel\" " +
        "objtype=\"site\" objname=\"sensor_site\" user=\"1.5 2.5\"/></sensors>";
    var mjcfElement = Parse(mjcfString, "user");
    _sensor.ParseMjcf(mjcfElement);

    Assert.That(_sensor.Dimension, Is.EqualTo(3));
    Assert.That(_sensor.DataType, Is.EqualTo("axis"));
    Assert.That(_sensor.NeedStage, Is.EqualTo("vel"));
    Assert.That(_sensor.ObjType, Is.EqualTo("site"));
    Assert.That(_sensor.Object, Is.EqualTo(_site));
    Assert.That(_sensor.UserData, Is.EqualTo("1.5 2.5"));

    var exportDoc = new XmlDocument();
    var parentNode = exportDoc.CreateElement("parent");
    exportDoc.AppendChild(parentNode);
    parentNode.AppendChild(_site.GenerateMjcf("exported_site", exportDoc));
    var exported = _sensor.GenerateMjcf("exported_user", exportDoc);
    parentNode.AppendChild(exported);

    Assert.That(exported.Name, Is.EqualTo("user"));
    Assert.That(exported.GetAttribute("name"), Is.EqualTo("exported_user"));
    Assert.That(exported.GetAttribute("dim"), Is.EqualTo("3"));
    Assert.That(exported.GetAttribute("datatype"), Is.EqualTo("axis"));
    Assert.That(exported.GetAttribute("needstage"), Is.EqualTo("vel"));
    Assert.That(exported.GetAttribute("objtype"), Is.EqualTo("site"));
    Assert.That(exported.GetAttribute("objname"), Is.EqualTo("exported_site"));
    Assert.That(exported.GetAttribute("user"), Is.EqualTo("1.5 2.5"));
  }

  [Test]
  public unsafe void UserSensorReadsSensordataAtRuntime() {
    _sensor.Dimension = 3;
    var scene = MjScene.Instance;
    scene.CreateScene();

    Assert.That(_sensor.SensorReading.Length, Is.EqualTo(3));
    var adr = scene.Model->sensor_adr[_sensor.MujocoId];
    scene.Data->sensordata[adr + 0] = 1.25;
    scene.Data->sensordata[adr + 1] = -2.5;
    scene.Data->sensordata[adr + 2] = 4.75;
    scene.SyncUnityToMjState();

    Assert.That(_sensor.SensorReading[0], Is.EqualTo(1.25).Within(1e-6));
    Assert.That(_sensor.SensorReading[1], Is.EqualTo(-2.5).Within(1e-6));
    Assert.That(_sensor.SensorReading[2], Is.EqualTo(4.75).Within(1e-6));
  }
}
}
