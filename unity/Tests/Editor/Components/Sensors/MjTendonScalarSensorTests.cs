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
public class MjTendonScalarSensorTests {

  private MjTendonScalarSensor _sensor;
  private MjFixedTendon _tendon;
  private MjHingeJoint _joint;
  private XmlDocument _doc;

  [SetUp]
  public void SetUp() {
    _sensor = new GameObject("sensor").AddComponent<MjTendonScalarSensor>();
    _joint = new GameObject("joint").AddComponent<MjHingeJoint>();
    _tendon = new GameObject("tendon").AddComponent<MjFixedTendon>();
    _tendon.JointList.Add(new FixedTendonEntry { Joint = _joint });
    _sensor.Tendon = _tendon;

    _doc = new XmlDocument();
  }

  [TearDown]
  public void TearDown() {
    UnityEngine.Object.DestroyImmediate(_sensor.gameObject);
    UnityEngine.Object.DestroyImmediate(_tendon.gameObject);
    UnityEngine.Object.DestroyImmediate(_joint.gameObject);
  }

  private XmlElement Parse(string mjcfString, string tag) {
    _doc.LoadXml(mjcfString);
    var elementList = _doc.GetElementsByTagName(tag);
    return elementList[0] as XmlElement;
  }

  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonPos, "tendonpos")]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonVel, "tendonvel")]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitPos, "tendonlimitpos")]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitVel, "tendonlimitvel")]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitFrc, "tendonlimitfrc")]
  public void GenerateSensorName(
      MjTendonScalarSensor.AvailableSensors type, string expectedTag) {
    _sensor.SensorType = type;
    _doc.AppendChild(_sensor.GenerateMjcf("test_sensor", _doc));
    Assert.That(_doc.OuterXml, Does.Contain($"<{expectedTag}"));
  }

  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonPos)]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonVel)]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitPos)]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitVel)]
  [TestCase(MjTendonScalarSensor.AvailableSensors.TendonLimitFrc)]
  public void GenerateTendonReference(MjTendonScalarSensor.AvailableSensors type) {
    var parentNode = _doc.CreateElement("parent");
    _doc.AppendChild(parentNode);
    _sensor.SensorType = type;
    parentNode.AppendChild(_joint.GenerateMjcf("test_joint", _doc));
    parentNode.AppendChild(_tendon.GenerateMjcf("test_tendon", _doc));
    parentNode.AppendChild(_sensor.GenerateMjcf("test_sensor", _doc));
    Assert.That(_doc.OuterXml, Does.Contain("tendon=\"test_tendon\""));
  }

  [Test]
  public void GenerateWithoutTendonThrowsException() {
    _sensor.Tendon = null;
    Assert.That(
        () => { _sensor.GenerateMjcf("test_sensor", _doc); },
        Throws.TypeOf<NullReferenceException>());
  }

  [TestCase("tendonpos", MjTendonScalarSensor.AvailableSensors.TendonPos)]
  [TestCase("tendonvel", MjTendonScalarSensor.AvailableSensors.TendonVel)]
  [TestCase("tendonlimitpos", MjTendonScalarSensor.AvailableSensors.TendonLimitPos)]
  [TestCase("tendonlimitvel", MjTendonScalarSensor.AvailableSensors.TendonLimitVel)]
  [TestCase("tendonlimitfrc", MjTendonScalarSensor.AvailableSensors.TendonLimitFrc)]
  public void ParsingSensorType(
      string tag, MjTendonScalarSensor.AvailableSensors expectedType) {
    var mjcfString = $"<sensors><{tag} tendon=\"tendon\"/></sensors>";
    var mjcfElement = Parse(mjcfString, tag);
    _sensor.ParseMjcf(mjcfElement);
    Assert.That(_sensor.SensorType, Is.EqualTo(expectedType));
  }

  [TestCase("tendonpos")]
  [TestCase("tendonvel")]
  [TestCase("tendonlimitpos")]
  [TestCase("tendonlimitvel")]
  [TestCase("tendonlimitfrc")]
  public void ParsingReferenceToExistingTendon(string tag) {
    var mjcfString = $"<sensors><{tag} tendon=\"tendon\"/></sensors>";
    var mjcfElement = Parse(mjcfString, tag);
    _sensor.Tendon = null;
    _sensor.ParseMjcf(mjcfElement);
    Assert.That(_sensor.Tendon, Is.EqualTo(_tendon));
  }

  [TestCase("tendonpos")]
  [TestCase("tendonvel")]
  [TestCase("tendonlimitpos")]
  [TestCase("tendonlimitvel")]
  [TestCase("tendonlimitfrc")]
  public void ParsingReferenceToMissingTendonThrowsException(string tag) {
    var mjcfString = $"<sensors><{tag} tendon=\"missing_tendon\"/></sensors>";
    var mjcfElement = Parse(mjcfString, tag);
    Assert.That(() => { _sensor.ParseMjcf(mjcfElement); }, Throws.TypeOf<ArgumentException>());
  }
}
}
