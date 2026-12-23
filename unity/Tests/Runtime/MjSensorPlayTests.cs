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

using System;
using System.Collections;
using System.Collections.Generic;
using System.Xml;
using NUnit.Framework;
using UnityEngine;
using UnityEngine.TestTools;
using UnityEngine.TestTools.Utils;

namespace Mujoco {

[TestFixture]
public class MjSensorPlayTests {
  private MjBody _body;
  private MjSite _site;
  private MjGeom _geom;
  private MjHingeJoint _joint;
  private MjSiteQuaternionSensor _siteQuatSensor0;
  private MjSiteQuaternionSensor _siteQuatSensor;
  private MjSiteVectorSensor _siteVectorSensor;
  private MjGeomQuaternionSensor _geomQuatSensor;
  private MjGeomVectorSensor _geomVectorSensor;
  private MjBodyQuaternionSensor _bodyQuatSensor;
  private MjBodyVectorSensor _bodyVectorSensor;
  private MjScene _scene;

  [SetUp]
  public void SetUp() {
    _scene = MjScene.Instance;
    _body = new GameObject("body").AddComponent<MjBody>();
    _site = new GameObject("site").AddComponent<MjSite>();
    _geom = new GameObject("geom").AddComponent<MjGeom>();
    _siteQuatSensor0 = new GameObject("sq0").AddComponent<MjSiteQuaternionSensor>();
    _siteQuatSensor0.Site = _site;
    _siteQuatSensor = new GameObject("sq").AddComponent<MjSiteQuaternionSensor>();
    _siteQuatSensor.Site = _site;
    _siteVectorSensor = new GameObject("sv").AddComponent<MjSiteVectorSensor>();
    _siteVectorSensor.Site = _site;
    _siteVectorSensor.SensorType = MjSiteVectorSensor.AvailableSensors.FramePos;
    _geomQuatSensor = new GameObject("gq").AddComponent<MjGeomQuaternionSensor>();
    _geomQuatSensor.Geom = _geom;
    _geomVectorSensor = new GameObject("gv").AddComponent<MjGeomVectorSensor>();
    _geomVectorSensor.Geom = _geom;
    _geomVectorSensor.SensorType = MjGeomVectorSensor.AvailableSensors.FramePos;
    _bodyQuatSensor = new GameObject("bq").AddComponent<MjBodyQuaternionSensor>();
    _bodyQuatSensor.Body = _body;
    _bodyVectorSensor = new GameObject("bv").AddComponent<MjBodyVectorSensor>();
    _bodyVectorSensor.Body = _body;
    _bodyVectorSensor.SensorType = MjBodyVectorSensor.AvailableSensors.FramePos;
    _site.transform.position = new Vector3(1, 2, 3);
    _site.transform.rotation = new Quaternion(0, 1, 2, 3);
    _geom.transform.position = new Vector3(4, 5, 6);
    _geom.transform.rotation = new Quaternion(4, 5, 6, 7);
    _body.transform.position = new Vector3(7, 8, 9);
    _body.transform.rotation = new Quaternion(7, 8, 9, 9);
    _scene.CreateScene(); // compilation happens here
  }

  [TearDown]
  public void TearDown() {
    GameObject.DestroyImmediate(_site.gameObject);
    GameObject.DestroyImmediate(_body.gameObject);
    GameObject.DestroyImmediate(_geom.gameObject);
    GameObject.DestroyImmediate(_siteQuatSensor0.gameObject);
    GameObject.DestroyImmediate(_siteQuatSensor.gameObject);
    GameObject.DestroyImmediate(_siteVectorSensor.gameObject);
    GameObject.DestroyImmediate(_geomQuatSensor.gameObject);
    GameObject.DestroyImmediate(_geomVectorSensor.gameObject);
    GameObject.DestroyImmediate(_bodyQuatSensor.gameObject);
    GameObject.DestroyImmediate(_bodyVectorSensor.gameObject);
    GameObject.DestroyImmediate(_scene.gameObject);
    GameObject.DestroyImmediate(MjScene.Instance);
  }

  [UnityTest]
  public IEnumerator CheckSensorData() {
    yield return new WaitForFixedUpdate(); // updating the transform
    yield return new WaitForFixedUpdate(); // updating the transform
    var vecComparer = new Vector3EqualityComparer(1e-4f);
    Assert.That(
        _siteVectorSensor.SensorReading,
        Is.EqualTo(_site.transform.position).Using(vecComparer));
    Assert.That(
        _geomVectorSensor.SensorReading,
        Is.EqualTo(_geom.transform.position).Using(vecComparer));
    Assert.That(
        _bodyVectorSensor.SensorReading,
        Is.EqualTo(_body.transform.position).Using(vecComparer));

    Assert.That(
      Quaternion.Angle(_siteQuatSensor0.SensorReading, _site.transform.rotation.normalized),
      Is.EqualTo(0).Within(1e-3));
    Assert.That(
      Quaternion.Angle(_siteQuatSensor.SensorReading, _site.transform.rotation.normalized),
      Is.EqualTo(0).Within(1e-3));
    Assert.That(
      Quaternion.Angle(_geomQuatSensor.SensorReading, _geom.transform.rotation.normalized),
      Is.EqualTo(0).Within(1e-3));
    Assert.That(
      Quaternion.Angle(_bodyQuatSensor.SensorReading, _body.transform.rotation.normalized),
      Is.EqualTo(0).Within(1e-3));
  }

  private unsafe void InitializePlaySensorState(MjSlideJoint slideJoint, MjBallJoint ballJoint) {
    _scene.Data->qpos[slideJoint.QposAddress] = 0.2;
    _scene.Data->qvel[slideJoint.DofAddress] = 0.5;
    _scene.Data->qvel[ballJoint.DofAddress + 0] = 1.5;
    _scene.Data->qvel[ballJoint.DofAddress + 1] = -2.0;
    _scene.Data->qvel[ballJoint.DofAddress + 2] = 0.8;
  }

  private unsafe float GetModelTimestep() {
    return (float)_scene.Model->opt.timestep;
  }

  private unsafe void AssertRuntimeTendonAndUserReadings(
      MjFixedTendon tendon,
      MjTendonScalarSensor tendonPos,
      MjTendonScalarSensor tendonVel,
      MjTendonScalarSensor tendonLimPos,
      MjTendonScalarSensor tendonLimVel,
      MjTendonScalarSensor tendonLimFrc,
      MjUserSensor userSensor) {
    Assert.That(
        tendonPos.SensorReading,
        Is.EqualTo(_scene.Data->ten_length[tendon.MujocoId]).Within(1e-6));
    Assert.That(
        tendonVel.SensorReading,
        Is.EqualTo(_scene.Data->ten_velocity[tendon.MujocoId]).Within(1e-6));
    Assert.That(tendonLimPos.SensorReading, Is.LessThan(0.0));
    Assert.That(tendonLimVel.SensorReading, Is.LessThan(0.0));
    Assert.That(tendonLimFrc.SensorReading, Is.GreaterThan(0.0));

    var uAdr = _scene.Model->sensor_adr[userSensor.MujocoId];
    _scene.Data->sensordata[uAdr + 0] = 3.25;
    _scene.Data->sensordata[uAdr + 1] = -7.5;
    _scene.SyncUnityToMjState();
    Assert.That(userSensor.SensorReading, Is.EqualTo(new double[] { 3.25, -7.5 }));
  }

  [UnityTest]
  public IEnumerator CheckTendonBallAndUserSensors() {
    var ballBody = new GameObject("ball_body").AddComponent<MjBody>();
    var ballInertial = new GameObject("ball_inertial").AddComponent<MjInertial>();
    ballInertial.transform.parent = ballBody.transform;
    var ballJoint = new GameObject("ball_joint").AddComponent<MjBallJoint>();
    ballJoint.transform.parent = ballBody.transform;

    var slideBody = new GameObject("slide_body").AddComponent<MjBody>();
    var slideInertial = new GameObject("slide_inertial").AddComponent<MjInertial>();
    slideInertial.transform.parent = slideBody.transform;
    var slideJoint = new GameObject("slide_joint").AddComponent<MjSlideJoint>();
    slideJoint.transform.parent = slideBody.transform;

    var tendon = new GameObject("fixed_tendon").AddComponent<MjFixedTendon>();
    tendon.JointList.Add(new FixedTendonEntry { Joint = slideJoint, Coefficient = 2.0f });
    tendon.Solver.Limited = true;
    tendon.RangeLower = -0.1f;
    tendon.RangeUpper = 0.1f;

    var tendonPos = new GameObject("tp").AddComponent<MjTendonScalarSensor>();
    tendonPos.SensorType = MjTendonScalarSensor.AvailableSensors.TendonPos;
    tendonPos.Tendon = tendon;
    var tendonVel = new GameObject("tv").AddComponent<MjTendonScalarSensor>();
    tendonVel.SensorType = MjTendonScalarSensor.AvailableSensors.TendonVel;
    tendonVel.Tendon = tendon;
    var tendonLimPos = new GameObject("tlp").AddComponent<MjTendonScalarSensor>();
    tendonLimPos.SensorType = MjTendonScalarSensor.AvailableSensors.TendonLimitPos;
    tendonLimPos.Tendon = tendon;
    var tendonLimVel = new GameObject("tlv").AddComponent<MjTendonScalarSensor>();
    tendonLimVel.SensorType = MjTendonScalarSensor.AvailableSensors.TendonLimitVel;
    tendonLimVel.Tendon = tendon;
    var tendonLimFrc = new GameObject("tlf").AddComponent<MjTendonScalarSensor>();
    tendonLimFrc.SensorType = MjTendonScalarSensor.AvailableSensors.TendonLimitFrc;
    tendonLimFrc.Tendon = tendon;

    var ballQuat = new GameObject("bqs").AddComponent<MjBallQuaternionSensor>();
    ballQuat.Joint = ballJoint;
    var ballAngVel = new GameObject("bavs").AddComponent<MjBallAngularVelocitySensor>();
    ballAngVel.Joint = ballJoint;

    var userSensor = new GameObject("us").AddComponent<MjUserSensor>();
    userSensor.Dimension = 2;

    try {
      _scene.DestroyScene();
      _scene.CreateScene();
      InitializePlaySensorState(slideJoint, ballJoint);

      yield return new WaitForFixedUpdate();
      // Check tendon and user sensors on step 1 while moving into the active upper limit.
      AssertRuntimeTendonAndUserReadings(
          tendon, tendonPos, tendonVel, tendonLimPos, tendonLimVel, tendonLimFrc, userSensor);

      var qPrev = ballQuat.SensorReading;
      yield return new WaitForFixedUpdate();
      var qCurr = ballQuat.SensorReading;

      // Verify ballquat matches body rotation in Unity.
      Assert.That(
          Quaternion.Angle(qCurr, ballBody.transform.rotation.normalized),
          Is.EqualTo(0).Within(1e-2));

      // Verify ballangvel matches the forward kinematic rotation step in Unity.
      var omega = ballAngVel.SensorReading;
      var dt = GetModelTimestep();
      var qPredicted =
          qPrev * Quaternion.AngleAxis(omega.magnitude * dt * Mathf.Rad2Deg, omega.normalized);
      Assert.That(Quaternion.Angle(qPredicted, qCurr), Is.LessThan(0.05f));
    } finally {
      GameObject.DestroyImmediate(userSensor.gameObject);
      GameObject.DestroyImmediate(ballAngVel.gameObject);
      GameObject.DestroyImmediate(ballQuat.gameObject);
      GameObject.DestroyImmediate(tendonLimFrc.gameObject);
      GameObject.DestroyImmediate(tendonLimVel.gameObject);
      GameObject.DestroyImmediate(tendonLimPos.gameObject);
      GameObject.DestroyImmediate(tendonVel.gameObject);
      GameObject.DestroyImmediate(tendonPos.gameObject);
      GameObject.DestroyImmediate(tendon.gameObject);
      GameObject.DestroyImmediate(slideJoint.gameObject);
      GameObject.DestroyImmediate(slideInertial.gameObject);
      GameObject.DestroyImmediate(slideBody.gameObject);
      GameObject.DestroyImmediate(ballJoint.gameObject);
      GameObject.DestroyImmediate(ballInertial.gameObject);
      GameObject.DestroyImmediate(ballBody.gameObject);
    }
  }
}
}

#endif
