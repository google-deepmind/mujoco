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
public class MjBallAngularVelocitySensorTests {

  private MjBallAngularVelocitySensor _sensor;
  private MjBallJoint _joint;
  private XmlDocument _doc;

  [SetUp]
  public void SetUp() {
    _sensor = new GameObject("sensor").AddComponent<MjBallAngularVelocitySensor>();
    _joint = new GameObject("ball_joint").AddComponent<MjBallJoint>();
    _sensor.Joint = _joint;

    _doc = new XmlDocument();
  }

  [TearDown]
  public void TearDown() {
    UnityEngine.Object.DestroyImmediate(_sensor.gameObject);
    UnityEngine.Object.DestroyImmediate(_joint.gameObject);
  }

  private XmlElement Parse(string mjcfString, string tag) {
    _doc.LoadXml(mjcfString);
    var elementList = _doc.GetElementsByTagName(tag);
    return elementList[0] as XmlElement;
  }

  [Test]
  public void GenerateSensorName() {
    _doc.AppendChild(_sensor.GenerateMjcf("test_sensor", _doc));
    Assert.That(_doc.OuterXml, Does.Contain("<ballangvel"));
  }

  [Test]
  public void GenerateJointReference() {
    var parentNode = _doc.CreateElement("parent");
    _doc.AppendChild(parentNode);
    parentNode.AppendChild(_joint.GenerateMjcf("test_ball", _doc));
    parentNode.AppendChild(_sensor.GenerateMjcf("test_sensor", _doc));
    Assert.That(_doc.OuterXml, Does.Contain("joint=\"test_ball\""));
  }

  [Test]
  public void GenerateWithoutJointThrowsException() {
    _sensor.Joint = null;
    Assert.That(
        () => { _sensor.GenerateMjcf("test_sensor", _doc); },
        Throws.TypeOf<NullReferenceException>());
  }

  [Test]
  public void ParsingReferenceToExistingBallJoint() {
    var mjcfString = "<sensors><ballangvel joint=\"ball_joint\"/></sensors>";
    var mjcfElement = Parse(mjcfString, "ballangvel");
    _sensor.Joint = null;
    _sensor.ParseMjcf(mjcfElement);
    Assert.That(_sensor.Joint, Is.EqualTo(_joint));
  }

  [Test]
  public void ParsingReferenceToMissingJointThrowsException() {
    var mjcfString = "<sensors><ballangvel joint=\"missing_joint\"/></sensors>";
    var mjcfElement = Parse(mjcfString, "ballangvel");
    Assert.That(() => { _sensor.ParseMjcf(mjcfElement); }, Throws.TypeOf<ArgumentException>());
  }

  [Test]
  public void ParsingMissingJointAttributeThrowsException() {
    var mjcfString = "<sensors><ballangvel/></sensors>";
    var mjcfElement = Parse(mjcfString, "ballangvel");
    Assert.That(
        () => { _sensor.ParseMjcf(mjcfElement); },
        Throws.TypeOf<NullReferenceException>());
  }
}
}
