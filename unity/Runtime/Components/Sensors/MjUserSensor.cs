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
using System.Globalization;
using System.Xml;

namespace Mujoco {

public class MjUserSensor : MjBaseSensor {

  public String Name;
  public int Dimension = 0;
  public String UserData;
  public MjComponent Object;
  public string ObjType;
  public string DataType;
  public string NeedStage;

  public double[] SensorReading { get; private set; } = Array.Empty<double>();

  protected override XmlElement ToMjcf(XmlDocument doc) {
    if (Dimension <= 0) {
      throw new MissingFieldException("Dimension should be larger than 0.");
    }
    var mjcf = doc.CreateElement("user");
    if (!string.IsNullOrEmpty(Name)) {
      mjcf.SetAttribute("name", Name);
    }
    mjcf.SetAttribute("dim", MjEngineTool.MakeLocaleInvariant($"{Dimension}"));
    if (Object != null && !string.IsNullOrEmpty(ObjType)) {
      mjcf.SetAttribute("objtype", ObjType);
      mjcf.SetAttribute("objname", Object.MujocoName);
    }
    if (!string.IsNullOrEmpty(DataType)) {
      mjcf.SetAttribute("datatype", DataType);
    }
    if (!string.IsNullOrEmpty(NeedStage)) {
      mjcf.SetAttribute("needstage", NeedStage);
    }
    if (!String.IsNullOrEmpty(UserData)) {
      mjcf.SetAttribute("user", UserData);
    }
    return mjcf;
  }

  protected override void FromMjcf(XmlElement mjcf) {
    Name = mjcf.GetAttribute("name");
    if (mjcf.HasAttribute("dim")) {
      int.TryParse(
          mjcf.GetAttribute("dim"), NumberStyles.Integer, CultureInfo.InvariantCulture,
          out Dimension);
    } else {
      Dimension = 1;
    }
    UserData = mjcf.GetAttribute("user");
    DataType = mjcf.GetStringAttribute("datatype", string.Empty);
    NeedStage = mjcf.GetStringAttribute("needstage", string.Empty);
    ObjType = mjcf.GetStringAttribute("objtype", string.Empty);
    if (!string.IsNullOrEmpty(ObjType) && mjcf.HasAttribute("objname")) {
      Object = mjcf.GetObjectReferenceAttribute<MjComponent>("objname");
    }
  }

  protected override unsafe void OnBindToRuntime(
      MujocoLib.mjModel_* model, MujocoLib.mjData_* data) {
    base.OnBindToRuntime(model, data);
    SensorReading = new double[model->sensor_dim[MujocoId]];
  }

  public override unsafe void OnSyncState(MujocoLib.mjData_* data) {
    for (var i = 0; i < SensorReading.Length; ++i) {
      SensorReading[i] = data->sensordata[_sensorAddress + i];
    }
  }
}
}
