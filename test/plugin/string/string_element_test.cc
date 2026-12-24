// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     https://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Tests for the mujoco.string plugin: pitch against the analytic string,
// fretting, inharmonicity, decay, timestep independence, pick, reactions,
// tuning, resonating bodies, state.

#include <cmath>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include "absl/strings/str_cat.h"
#include "absl/strings/str_format.h"
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

using ::testing::HasSubstr;
using ::testing::IsNull;
using ::testing::NotNull;
using StringElementTest = MujocoTest;

constexpr double kLength = 0.648;  // scale length, m
constexpr double kMu = 6.588e-3;   // A2 string, kg/m
constexpr double kPitch = 110.0;   // Hz

std::string Config(const std::vector<std::pair<std::string, std::string>>& kv) {
  std::string out;
  for (const auto& [k, v] : kv)
    absl::StrAppend(&out, "<config key=\"", k, "\" value=\"", v, "\"/>");
  return out;
}

std::string StringXml(const std::string& config, double timestep,
                      const std::string& world = "",
                      const std::string& nut = "<site name=\"nut\"/>") {
  return absl::StrFormat(R"(
  <mujoco>
    <extension>
      <plugin plugin="mujoco.string">
        <instance name="s">%s</instance>
      </plugin>
    </extension>
    <option timestep="%.9g" gravity="0 0 0"/>
    <worldbody>
      %s
      <site name="saddle" pos="%.9g 0 0"/>
      %s
    </worldbody>
    <sensor><plugin name="s" instance="s"/></sensor>
  </mujoco>)",
                         config, timestep, nut, kLength, world);
}

std::string BaseConfig(const std::string& extra = "") {
  return Config({{"nut", "nut"},
                 {"saddle", "saddle"},
                 {"mu", absl::StrCat(kMu)},
                 {"pitch", absl::StrCat(kPitch)},
                 {"t60", "4 1"},
                 {"pluck", "0.2 0.001"}}) +
         extra;
}

// steps the model and records the deflection sensor (sensordata[3])
std::vector<double> Record(const mjModel* m, mjData* d, double seconds) {
  int steps = (int)std::lround(seconds / m->opt.timestep);
  std::vector<double> out;
  out.reserve(steps);
  for (int i = 0; i < steps; ++i) {
    mj_step(m, d);
    out.push_back(d->sensordata[3]);
  }
  return out;
}

// magnitude^2 of the Hann-windowed DTFT of x at frequency f
double Power(const std::vector<double>& x, double fs, double f) {
  const int n = x.size();
  double mean = 0;
  for (double v : x) mean += v / n;
  double re = 0, im = 0, w = 2 * mjPI * f / fs;
  for (int i = 0; i < n; ++i) {
    double win = 0.5 * (1 - std::cos(2 * mjPI * i / (n - 1)));
    re += (x[i] - mean) * win * std::cos(w * i);
    im -= (x[i] - mean) * win * std::sin(w * i);
  }
  return re * re + im * im;
}

// frequency of the spectral peak within +-10% of guess
double PeakFrequency(const std::vector<double>& x, double fs, double guess) {
  double best = guess, best_p = -1, step = guess * 0.002;
  for (double f = 0.9 * guess; f <= 1.1 * guess; f += step) {
    double p = Power(x, fs, f);
    if (p > best_p) best_p = p, best = f;
  }
  double lo = best - step, hi = best + step;
  for (int i = 0; i < 60; ++i) {
    double a = lo + (hi - lo) / 3, b = hi - (hi - lo) / 3;
    (Power(x, fs, a) < Power(x, fs, b) ? lo : hi) =
        (Power(x, fs, a) < Power(x, fs, b) ? a : b);
  }
  return 0.5 * (lo + hi);
}

// full precision: absl::StrCat prints doubles with only 6 significant digits
std::string Num(double v) { return absl::StrFormat("%.17g", v); }

double Cents(double f, double ref) { return 1200 * std::log2(f / ref); }

struct Loaded {
  MjModelPtr m;
  MjDataPtr d;
};

Loaded Load(const std::string& xml) {
  char error[1024] = {0};
  MjModelPtr m = LoadModelFromString(xml, error, sizeof(error));
  EXPECT_THAT(m.get(), NotNull()) << error;
  if (!m) return {};
  MjDataPtr d = MakeData(m);
  return {std::move(m), std::move(d)};
}

TEST_F(StringElementTest, OpenStringMatchesMersenne) {
  auto [m, d] = Load(StringXml(BaseConfig(), 5e-5));
  ASSERT_THAT(m.get(), NotNull());
  std::vector<double> x = Record(m.get(), d.get(), 1.0);

  // sensors: tension from Mersenne's law, nominal frequency = pitch
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  EXPECT_THAT(d->sensordata[0], MjNear(kLength, 1e-12, 1e-5));
  EXPECT_THAT(d->sensordata[1],
              MjNear(tension, 1e-9 * tension, 1e-4 * tension));
  EXPECT_THAT(d->sensordata[2], MjNear(kPitch, 1e-9, 1e-3));

  // simulated pitch
  double f = PeakFrequency(x, 1 / m->opt.timestep, kPitch);
  EXPECT_NEAR(Cents(f, kPitch), 0.0, MjTol(0.1, 0.5)) << "f = " << f;
}

TEST_F(StringElementTest, FretsShortenTheSpeakingLength) {
  for (double fret = 1; fret <= 12; ++fret) {
    auto [m, d] = Load(
        StringXml(BaseConfig(Config({{"fret", absl::StrCat(fret)}})), 5e-5));
    ASSERT_THAT(m.get(), NotNull());
    std::vector<double> x = Record(m.get(), d.get(), 1.0);
    double expected = kPitch * std::pow(2.0, fret / 12);
    EXPECT_THAT(d->sensordata[0],
                MjNear(kLength * std::pow(2.0, -fret / 12), 1e-12, 1e-5));
    EXPECT_THAT(d->sensordata[2], MjNear(expected, 1e-9, 1e-2));
    double f = PeakFrequency(x, 1 / m->opt.timestep, expected);
    EXPECT_NEAR(Cents(f, expected), 0.0, MjTol(0.1, 0.5))
        << "fret " << fret << ": f = " << f;
  }
}

TEST_F(StringElementTest, FretActuatorRetunesARingingString) {
  std::string xml =
      StringXml(BaseConfig(Config({{"fretactuator", "fret"}})), 5e-5);
  xml.replace(xml.find("</mujoco>"), 9, R"(
    <actuator><general name="fret" site="saddle" gainprm="0" biasprm="0 0 0"/></actuator>
  </mujoco>)");
  auto [m, d] = Load(xml);
  ASSERT_THAT(m.get(), NotNull());
  Record(m.get(), d.get(), 0.2);  // ring open
  d->ctrl[0] = 7;                 // then fret at the 7th fret while it rings
  std::vector<double> x = Record(m.get(), d.get(), 1.0);
  double expected = kPitch * std::pow(2.0, 7.0 / 12);
  EXPECT_THAT(d->sensordata[0],
              MjNear(kLength * std::pow(2.0, -7.0 / 12), 1e-12, 1e-5));
  double f = PeakFrequency(x, 1 / m->opt.timestep, expected);
  EXPECT_NEAR(Cents(f, expected), 0.0, MjTol(0.1, 0.5)) << "f = " << f;
  double peak = 0;
  for (double v : x) peak = std::max(peak, std::abs(v));
  EXPECT_GT(peak, 1e-4) << "the speaking part keeps ringing after fretting";
}

TEST_F(StringElementTest, BendingStiffnessRaisesPitch) {
  // B = pi^2 EI / (T L^2) = 0.02 -> fundamental sqrt(1 + B) = +17 cents
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  double b = 0.02, ei = b * tension * kLength * kLength / (mjPI * mjPI);
  auto [m, d] = Load(StringXml(BaseConfig(Config({{"ei", Num(ei)}})), 5e-5));
  ASSERT_THAT(m.get(), NotNull());
  std::vector<double> x = Record(m.get(), d.get(), 1.0);
  double expected = kPitch * std::sqrt(1 + b);
  EXPECT_THAT(d->sensordata[2], MjNear(expected, 1e-9, 1e-2));
  double f = PeakFrequency(x, 1 / m->opt.timestep, expected);
  EXPECT_NEAR(Cents(f, expected), 0.0, MjTol(0.2, 0.5)) << "f = " << f;
}

TEST_F(StringElementTest, FundamentalDecaysAtT60) {
  auto [m, d] = Load(StringXml(BaseConfig(), 5e-5));  // t60 at f0 = 4 s
  ASSERT_THAT(m.get(), NotNull());
  std::vector<double> x = Record(m.get(), d.get(), 1.5);
  int w = x.size() / 6;  // 0.25 s windows at t = 0 and t = 1 s
  std::vector<double> early(x.begin(), x.begin() + w),
      late(x.end() - 2 * w, x.end() - w);
  double fs = 1 / m->opt.timestep;
  double db =
      10 * std::log10(Power(early, fs, kPitch) / Power(late, fs, kPitch));
  EXPECT_NEAR(db / 1.0, 60.0 / 4, MjTol(1.0, 1.0)) << "dB lost in 1 s";
}

TEST_F(StringElementTest, PitchDoesNotDependOnTimestep) {
  // internal sub-steps keep the string stable and in tune at coarse model
  // timesteps
  for (double dt : {1e-3, 2e-4}) {
    auto [m, d] = Load(StringXml(BaseConfig(), dt));
    ASSERT_THAT(m.get(), NotNull());
    std::vector<double> x = Record(m.get(), d.get(), 2.0);
    double peak = 0;
    for (double v : x) peak = std::max(peak, std::abs(v));
    EXPECT_LE(peak, (mjtNum)0.001) << "dt " << dt;  // never above the pluck
    double f = PeakFrequency(x, 1 / dt, kPitch);
    EXPECT_NEAR(Cents(f, kPitch), 0.0, MjTol(0.1, 0.5))
        << "dt " << dt << ": f = " << f;
  }
}

// kinetic plus potential energy of the horizontal polarization, from the state
// layout documented in the README: rate and start at 6 and 7, then u, u_prev
// plugin state: a header of kHeader numbers (index 6 is the sample rate, 7 the
// domain start, 8 the saddle displacement, 9 the creep strain), then u, u_prev,
// w, w_prev on N+1 nodes each
constexpr int kHeader = 10;

double Energy(const mjModel* m, const mjData* d, double ea = 0) {
  const int n = (m->plugin_statenum[0] - kHeader) / 4 - 1;
  const double k = 1 / d->plugin_state[6];
  const double h = kLength * (1 - d->plugin_state[7]) / n;
  const double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  double kinetic = 0, stretch = 0;
  for (int polarization = 0; polarization < 2; ++polarization) {
    const mjtNum* u = d->plugin_state + kHeader + 2 * polarization * (n + 1);
    const mjtNum* up = u + n + 1;
    for (int l = 0; l < n; ++l) {
      double v = (u[l] - up[l]) / k;
      kinetic += 0.5 * kMu * h * v * v;
      stretch += (u[l + 1] - u[l]) * (up[l + 1] - up[l]) / h;
    }
  }
  return kinetic + 0.5 * tension * stretch +
         ea / (8 * kLength) * stretch * stretch;
}

std::string LosslessConfig(const std::string& amplitude,
                           const std::string& extra) {
  return Config({{"nut", "nut"},
                 {"saddle", "saddle"},
                 {"mu", absl::StrCat(kMu)},
                 {"pitch", absl::StrCat(kPitch)},
                 {"t60", "10000 10000"},
                 {"pluck", "0.3 " + amplitude}}) +
         extra;
}

TEST_F(StringElementTest, HardPluckConservesEnergy) {
  // 25 mm is far more than a real string survives: the tension rises by two
  // thirds, and computed explicitly it would feed energy to the grid
  const double ea = 2.6e4;
  auto [m, d] =
      Load(StringXml(LosslessConfig("0.025", Config({{"ea", "26000"}})), 1e-4));
  mj_step(m.get(), d.get());
  const double energy = Energy(m.get(), d.get(), ea);
  EXPECT_GT(d->sensordata[1], 1.5 * kMu * std::pow(2 * kLength * kPitch, 2));
  for (int i = 0; i < 20000; ++i) mj_step(m.get(), d.get());
  EXPECT_NEAR(Energy(m.get(), d.get(), ea) / energy, 1, MjTol(5e-3, 2e-2));
}

TEST_F(StringElementTest, ChangingTheTimestepKeepsTheEnergy) {
  auto [m, d] = Load(StringXml(LosslessConfig("0.001", ""), 1.0 / 48000));
  for (int i = 0; i < 2000; ++i) mj_step(m.get(), d.get());
  const double energy = Energy(m.get(), d.get());
  const double rate = d->plugin_state[6];
  m->opt.timestep = 1.0 / 20000;
  for (int i = 0; i < 2000; ++i) mj_step(m.get(), d.get());
  EXPECT_NE(d->plugin_state[6], rate);
  EXPECT_NEAR(Energy(m.get(), d.get()) / energy, 1, MjTol(3e-3, 1e-2));
}

TEST_F(StringElementTest, FrettingARingingStringAddsNoEnergy) {
  const std::string actuator =
      "</worldbody><actuator><general name=\"fret\" site=\"saddle\" "
      "gainprm=\"0\"/></actuator><worldbody>";
  auto [m, d] = Load(
      StringXml(LosslessConfig("0.001", Config({{"fretactuator", "fret"}})),
                1.0 / 48000, actuator));
  double energy = 0;
  for (int fret : {0, 7, 12, 3, 5, 12, 1}) {
    d->ctrl[0] = fret;
    for (int i = 0; i < 1000; ++i) mj_step(m.get(), d.get());
    const double now = Energy(m.get(), d.get());
    if (fret) {
      EXPECT_LT(now, energy * (1 + 1e-2)) << "fret " << fret;
    }
    energy = now;
  }
}

TEST_F(StringElementTest, TensionPullsTheAnchors) {
  std::string nut = R"(<body name="peg"><joint type="slide" axis="1 0 0"/>
                       <geom size="0.001" mass="0.01"/><site name="nut"/></body>)";
  std::string config = Config({{"nut", "nut"},
                               {"saddle", "saddle"},
                               {"mu", absl::StrCat(kMu)},
                               {"pitch", absl::StrCat(kPitch)}});
  auto [m, d] = Load(StringXml(config, 1e-4, "", nut));
  ASSERT_THAT(m.get(), NotNull());
  mj_forward(m.get(), d.get());
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  EXPECT_THAT(d->qfrc_passive[0],
              MjNear(tension, 1e-9 * tension, 1e-4 * tension));
}

TEST_F(StringElementTest, FingerFretsTheStringAtTheNextFret) {
  // fingertips behind frets 2 and 5; the string frets once a finger pushes it
  // onto the crown ahead of it, and the highest pressed fret wins
  const double action = 0.002, reach = 0.006 + 0.0005;  // finger + string
  const double x2 = kLength * (1 - std::pow(2.0, -2.0 / 12));
  const double x5 = kLength * (1 - std::pow(2.0, -5.0 / 12));
  std::string fingers = absl::StrFormat(
      R"(<body mocap="true" pos="%.17g 0 0.02"><geom name="index" size="0.006"
           contype="0" conaffinity="0"/></body>
         <body mocap="true" pos="%.17g 0 0.02"><geom name="ring" size="0.006"
           contype="0" conaffinity="0"/></body>)",
      x2 - 0.006, x5 - 0.004);
  auto [m, d] =
      Load(StringXml(BaseConfig(Config({{"action", absl::StrCat(action)},
                                        {"fingers", "index ring"}})),
                     5e-5, fingers));
  ASSERT_THAT(m.get(), NotNull());
  // depth: how far the finger pushes the string toward the fretboard
  auto press = [&](int finger, double depth) {
    d->mocap_pos[3 * finger + 2] = reach - depth;
    for (int i = 0; i < 20; ++i) mj_step(m.get(), d.get());
  };
  auto speaking = [&] { return d->sensordata[0]; };

  press(1, 0.5 * action);  // touching, not on the crown: still open
  EXPECT_THAT(speaking(), MjNear(kLength, 1e-12, 1e-5));
  press(1, 1.05 * action);  // on the crown of fret 5
  EXPECT_THAT(speaking(),
              MjNear(kLength * std::pow(2.0, -5.0 / 12), 1e-12, 1e-5));
  std::vector<double> x = Record(m.get(), d.get(), 1.0);
  double expected = kPitch * std::pow(2.0, 5.0 / 12);
  double f = PeakFrequency(x, 1 / m->opt.timestep, expected);
  EXPECT_NEAR(Cents(f, expected), 0.0, MjTol(0.1, 0.5)) << "f = " << f;

  press(0, 1.2 * action);  // a lower fret pressed too: the higher one wins
  EXPECT_THAT(speaking(),
              MjNear(kLength * std::pow(2.0, -5.0 / 12), 1e-12, 1e-5));
  press(1, -0.01);  // lift the ring finger: fret 2 takes over
  EXPECT_THAT(speaking(),
              MjNear(kLength * std::pow(2.0, -2.0 / 12), 1e-12, 1e-5));
  press(0, -0.01);  // all fingers off: open
  EXPECT_THAT(speaking(), MjNear(kLength, 1e-12, 1e-5));
}

TEST_F(StringElementTest, PressedStringPushesBackOnTheFinger) {
  // a finger holding the string down behind fret 5 feels the tension of the
  // string bent from the nut down under it and up over the fret crown
  // action 0.5 mm at fret 1 and 2 mm at fret 12, linear in between
  const double depth = 0.003, reach = 0.006 + 0.0005;
  const double x1 = kLength * (1 - std::pow(2.0, -1.0 / 12));
  const double x5 = kLength * (1 - std::pow(2.0, -5.0 / 12)), xf = x5 - 0.004;
  const double action = 0.0005 + 0.0015 * (x5 - x1) / (kLength / 2 - x1);
  std::string finger = absl::StrFormat(
      R"(<body pos="%.17g 0 %.17g"><joint type="slide" axis="0 0 1"/>
           <geom name="tip" size="0.006" mass="0.01" contype="0"
             conaffinity="0"/></body>)",
      xf, reach - depth);
  std::string config = Config({{"nut", "nut"},
                               {"saddle", "saddle"},
                               {"mu", absl::StrCat(kMu)},
                               {"pitch", absl::StrCat(kPitch)},
                               {"action", "0.0005 0.002"},
                               {"fingers", "tip"}});
  auto [m, d] = Load(StringXml(config, 1e-4, finger));
  ASSERT_THAT(m.get(), NotNull());
  mj_step(m.get(), d.get());  // the step frets the string
  d->qpos[0] = 0;
  d->qvel[0] = 0;
  mj_forward(m.get(), d.get());
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  double up =
      tension * (depth / std::hypot(xf, depth) +
                 (depth - action) / std::hypot(x5 - xf, depth - action));
  EXPECT_THAT(d->qfrc_passive[0], MjNear(up, 1e-9 * up, 1e-4 * up));
  EXPECT_THAT(d->sensordata[0],
              MjNear(kLength * std::pow(2.0, -5.0 / 12), 1e-12, 1e-5));
}

TEST_F(StringElementTest, PickPlucksTheString) {
  std::string pick =
      R"(<body name="pick" mocap="true" pos="0.52 -0.006 -0.0005">
                          <geom name="pick" type="sphere" size="0.0015"
                                contype="0" conaffinity="0"/></body>)";
  std::string config = Config({{"nut", "nut"},
                               {"saddle", "saddle"},
                               {"mu", absl::StrCat(kMu)},
                               {"pitch", absl::StrCat(kPitch)},
                               {"pick", "pick"}});
  auto [m, d] = Load(StringXml(config, 5e-5, pick));
  ASSERT_THAT(m.get(), NotNull());
  mjtNum max_force = 0;
  for (int i = 0; i < 400; ++i) {  // sweep the pick across the string in 20 ms
    d->mocap_pos[1] = -0.006 + 0.012 * i / 399.0;
    mj_step(m.get(), d.get());
    const mjtNum* f = d->plugin_state + m->plugin_stateadr[0];
    max_force = std::max(max_force, mju_norm3(f));
  }
  std::vector<double> x = Record(m.get(), d.get(), 0.05);
  double peak = 0;
  for (double v : x) peak = std::max(peak, std::abs(v));
  EXPECT_GT(max_force, 0.1) << "string should push back on the pick (N)";
  EXPECT_GT(peak, 3e-4) << "string should ring after the pick passes (m)";
}

TEST_F(StringElementTest, TiltedCapsulePickSnapsTheStringOffItsTip) {
  // a pick leaning into the stroke pushes the string along its edge until it
  // slips off the tip: a clean release, and the reaction acts on the pick body
  std::string pick = R"(<body name="pick" pos="0.52 -0.006 0">
                          <joint name="slide" type="slide" axis="0 1 0" damping="20"/>
                          <geom name="pick" type="capsule" size="0.0004"
                                fromto="0 0 -0.0008 0 0.00678 0.0091" mass="0.008"
                                contype="0" conaffinity="0"/></body>)";
  std::string config = Config({{"nut", "nut"},
                               {"saddle", "saddle"},
                               {"mu", absl::StrCat(kMu)},
                               {"pitch", absl::StrCat(kPitch)},
                               {"pick", "pick"},
                               {"radius", "0.0002"}});
  std::string xml = StringXml(config, 5e-5, pick);
  xml.replace(xml.find("</mujoco>"), 9, R"(
    <actuator><position joint="slide" kp="20000"/></actuator>
  </mujoco>)");
  auto [m, d] = Load(xml);
  ASSERT_THAT(m.get(), NotNull());
  mjtNum max_force = 0, max_torque_arm = 0;
  for (int i = 0; i < 600; ++i) {  // sweep 12 mm in 30 ms
    d->ctrl[0] = std::min(0.012, 0.012 * i / 400.0);
    mj_step(m.get(), d.get());
    const mjtNum* state = d->plugin_state + m->plugin_stateadr[0];
    max_force = std::max(max_force, mju_norm3(state));
    if (mju_norm3(state) > 0.1) {  // contact point height, while in contact
      max_torque_arm = std::max(max_torque_arm, std::abs(state[5]));
    }
  }
  std::vector<double> x = Record(m.get(), d.get(), 0.05);
  double peak = 0;
  for (double v : x) peak = std::max(peak, std::abs(v));
  EXPECT_GT(max_force, 0.5) << "N";
  EXPECT_GT(peak, 5e-4) << "string should ring after slipping off the tip (m)";
  EXPECT_LT(peak, 5e-3)
      << "release should happen near the tip, not drag the string (m)";
  EXPECT_LT(max_torque_arm, 0.0015)
      << "reaction acts where the string touches, near the tip (m)";
}

// A2 string wound on a tuner: 14:1 gear, 3 mm post, 0.1 m behind nut and saddle
constexpr double kEa = 2.6e4;
constexpr double kGear = 14, kPost = 0.003, kAfterlength = 0.1;
constexpr char kKnob[] = R"(
  <body pos="-0.1 0 0">
    <joint name="knob" type="hinge" axis="0 1 0"/>
    <geom size="0.01" mass="0.01"/>
  </body>)";

std::string TunerConfig(const std::string& extra = "") {
  return BaseConfig(Config({{"ea", absl::StrCat(kEa)},
                            {"peg", "knob"},
                            {"gear", absl::StrCat(kGear)},
                            {"postradius", absl::StrCat(kPost)},
                            {"afterlength", absl::StrCat(kAfterlength)}}) +
                    extra);
}

// tension of that string: unstretched length from the pitch at knob angle 0,
// then Hooke's law for the path the string takes
double StretchTension(double path, double knob) {
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  double rest = (kLength + kAfterlength) / (1 + tension / kEa);
  rest -= kPost * knob / kGear;
  return kEa * ((path + kAfterlength) / rest - 1);
}

TEST_F(StringElementTest, TunerStretchesTheString) {
  for (double knob : {-2.0, 0.0, 2.5}) {
    auto [m, d] = Load(StringXml(TunerConfig(), 5e-5, kKnob));
    ASSERT_THAT(m.get(), NotNull());
    std::vector<double> x;
    for (int i = 0; i < 20000; ++i) {
      d->qpos[0] = knob;  // held, as by the worm gear of a tuner
      d->qvel[0] = 0;
      mj_step(m.get(), d.get());
      if (i >= 1000) x.push_back(d->sensordata[3]);
    }
    double tension = StretchTension(kLength, knob);
    // the vibration stretches the string too, by up to 0.1 %
    EXPECT_THAT(d->sensordata[1],
                MjNear(tension, 1e-3 * tension, 2e-3 * tension));
    double f = PeakFrequency(x, 1 / m->opt.timestep, d->sensordata[2]);
    EXPECT_NEAR(Cents(f, d->sensordata[2]), 0.0, MjTol(1.0, 2.0))
        << "knob " << knob << ": f = " << f;
  }
}

TEST_F(StringElementTest, TunerFeelsTheTension) {
  auto [m, d] = Load(StringXml(TunerConfig(), 1e-4, kKnob));
  ASSERT_THAT(m.get(), NotNull());
  mj_forward(m.get(), d.get());
  // the sensor includes the stretch of the plucked shape, and so does the knob
  double torque = -d->sensordata[1] * kPost / kGear;
  EXPECT_LT(torque, 0);
  EXPECT_THAT(d->qfrc_passive[0],
              MjNear(torque, 1e-9, 1e-4 * std::abs(torque)));
}

TEST_F(StringElementTest, FrictionHoldsTheTunerUntilAHandTurnsIt) {
  // no actuator: the friction of the gears alone balances the string's pull
  constexpr char kFreeKnob[] = R"(
    <body>
      <joint name="knob" type="hinge" axis="0 1 0" damping="0.01"
             armature="1e-3" frictionloss="0.06"
             solimpfriction="0.9999 0.9999 0.001"/>
      <geom size="0.01" mass="0.005" contype="0" conaffinity="0"/>
    </body>)";
  auto [m, d] = Load(StringXml(TunerConfig(), 1e-4, kFreeKnob));
  ASSERT_THAT(m.get(), NotNull());
  while (d->time < 0.5) mj_step(m.get(), d.get());
  EXPECT_LT(std::abs(d->qpos[0]), 1e-3) << "let go, the knob stays";

  d->qfrc_applied[0] = 0.12;  // N m, about what two fingertips apply
  while (d->time < 0.6) mj_step(m.get(), d.get());
  const double turned = d->qpos[0];
  EXPECT_GT(turned, 0.1);
  const double pitch = d->sensordata[2];
  EXPECT_GT(pitch, kPitch);

  d->qfrc_applied[0] = 0;
  while (d->time < 1.1) mj_step(m.get(), d.get());
  EXPECT_THAT(d->qpos[0], MjNear(turned, 0.05, 0.05)) << "and stays tuned";
}

TEST_F(StringElementTest, SlackStringIsFiniteAndSilent) {
  auto [m, d] = Load(StringXml(TunerConfig(), 1e-4, kKnob));
  ASSERT_THAT(m.get(), NotNull());
  d->plugin_state[2] = 1;  // as if a pick was pushing when it went slack
  for (int i = 0; i < 2000; ++i) {
    d->qpos[0] = i < 1000 ? -30 : 0;  // let the string go, then tune it back
    d->qvel[0] = 0;
    mj_step(m.get(), d.get());
    for (int k = 0; k < m->nsensordata; ++k) {
      ASSERT_TRUE(std::isfinite(d->sensordata[k])) << "step " << i;
    }
    if (i == 999) {
      EXPECT_EQ(d->plugin_state[2], 0) << "no force left on the pick";
      // only its last wobble still stretches it
      EXPECT_LT(d->sensordata[1], 1);
      EXPECT_LT(d->sensordata[2], 0.1 * kPitch);
    }
  }
  EXPECT_THAT(d->sensordata[2], MjNear(kPitch, 0.1, 0.2));
}

TEST_F(StringElementTest, PressingAStringOntoAFretSharpensIt) {
  // 0.5 mm of action at fret 1 and 2.4 mm at fret 12
  auto [m, d] =
      Load(StringXml(Config({{"nut", "nut"},
                             {"saddle", "saddle"},
                             {"mu", absl::StrCat(kMu)},
                             {"pitch", absl::StrCat(kPitch)},
                             {"ea", absl::StrCat(kEa)},
                             {"peg", "knob"},
                             {"gear", absl::StrCat(kGear)},
                             {"postradius", absl::StrCat(kPost)},
                             {"afterlength", absl::StrCat(kAfterlength)},
                             {"action", "0.0005 0.0024"},
                             {"fret", "12"}}),
                     1e-4, kKnob));
  ASSERT_THAT(m.get(), NotNull());
  mj_forward(m.get(), d.get());
  // nut to crown to saddle: both halves of the string slope by 2.4 mm
  double path = 2 * std::hypot(kLength / 2, 0.0024);
  double tension = StretchTension(path, 0);
  EXPECT_THAT(d->sensordata[1], MjNear(tension, 1e-6, 1e-3 * tension));
  double cents = Cents(d->sensordata[2], 2 * kPitch);
  EXPECT_GT(cents, 1) << "a pressed string is a little sharp";
  EXPECT_LT(cents, 10);
}

TEST_F(StringElementTest, NewStringRelaxes) {
  auto [m, d] = Load(StringXml(
      BaseConfig(Config({{"ea", absl::StrCat(kEa)}, {"creep", "0.02 0.1"}})),
      1e-4));
  ASSERT_THAT(m.get(), NotNull());
  double tension = kMu * std::pow(2 * kLength * kPitch, 2);
  mj_forward(m.get(), d.get());
  EXPECT_THAT(d->sensordata[1],
              MjNear(tension, 2e-3 * tension, 3e-3 * tension));
  while (d->time < 0.1) mj_step(m.get(), d.get());  // one time constant
  double expected = tension * (1 - 0.02 * (1 - std::exp(-1.0)));
  EXPECT_THAT(d->sensordata[1],
              MjNear(expected, 2e-3 * tension, 3e-3 * tension));
  while (d->time < 1) mj_step(m.get(), d.get());
  EXPECT_THAT(d->sensordata[1],
              MjNear(0.98 * tension, 2e-3 * tension, 3e-3 * tension));
}

// a soundboard mode that moves with the saddle
std::string Soundboard(double frequency, double mass, double damping) {
  double stiffness = mass * std::pow(2 * mjPI * frequency, 2);
  return absl::StrFormat(R"(
      <body pos="%g 0 0">
        <joint name="top" type="slide" axis="0 0 1" stiffness="%.17g"
               damping="%.17g"/>
        <geom size="0.01" mass="%g"/>
      </body>)",
                         kLength, stiffness, damping, mass);
}

TEST_F(StringElementTest, StringAndSoundboardExchangeEnergy) {
  // no losses, both at 110 Hz: energy beats between string and soundboard
  std::string config = Config({{"nut", "nut"},
                               {"saddle", "saddle"},
                               {"mu", absl::StrCat(kMu)},
                               {"pitch", absl::StrCat(kPitch)},
                               {"t60", "9999 9999"},
                               {"pluck", "0.2 0.002 90"},
                               {"bridge", "top"}});
  auto [m, d] = Load(StringXml(config, 5e-5, Soundboard(kPitch, 0.075, 0)));
  ASSERT_THAT(m.get(), NotNull());
  auto board = [&m = m, &d = d]() {
    return 0.5 * m->body_mass[1] * d->qvel[0] * d->qvel[0] +
           0.5 * m->jnt_stiffness[0] * d->qpos[0] * d->qpos[0];
  };
  mj_step(m.get(), d.get());
  double initial = Energy(m.get(), d.get()) + board();
  double most = 0;
  for (int i = 0; i < 20000; ++i) {
    mj_step(m.get(), d.get());
    most = std::max(most, board());
    if (i % 100 == 0) {
      ASSERT_NEAR((Energy(m.get(), d.get()) + board()) / initial, 1.0,
                  MjTol(0.02, 0.03))
          << "step " << i;
    }
  }
  EXPECT_GT(most, 0.3 * initial);
}

TEST_F(StringElementTest, StringsRingInSympathyThroughTheBridge) {
  auto ring = [](double pitch) {
    auto string = [](const char* name, double pitch, const char* pluck) {
      return absl::StrFormat("<instance name=\"%s\">%s</instance>", name,
                             Config({{"nut", absl::StrCat(name, "_nut")},
                                     {"saddle", absl::StrCat(name, "_saddle")},
                                     {"mu", absl::StrCat(kMu)},
                                     {"pitch", absl::StrCat(pitch)},
                                     {"pluck", pluck},
                                     {"bridge", "top"}}));
    };
    auto [m, d] = Load(absl::StrFormat(
        R"(
        <mujoco>
          <extension>
            <plugin plugin="mujoco.string">%s%s</plugin>
          </extension>
          <option timestep="1e-4" gravity="0 0 0"/>
          <worldbody>
            <site name="a_nut"/>
            <site name="a_saddle" pos="%g 0 0"/>
            <site name="b_nut" pos="0 0.01 0"/>
            <site name="b_saddle" pos="%g 0.01 0"/>
            %s
          </worldbody>
          <sensor><plugin name="b" instance="b"/></sensor>
        </mujoco>)",
        string("a", kPitch, "0.2 0.001 90"), string("b", pitch, "0.2 0"),
        kLength, kLength, Soundboard(190, 0.075, 3)));
    if (!m) return 0.0;
    double peak = 0;
    while (d->time < 1) {
      mj_step(m.get(), d.get());
      peak = std::max(peak, std::abs((double)d->sensordata[4]));
    }
    return peak;
  };
  double unison = ring(kPitch), detuned = ring(kPitch * 1.03);
  EXPECT_GT(unison, 0.01) << "N on the bridge from the string nobody plucked";
  EXPECT_GT(unison, 2 * detuned);
}

TEST_F(StringElementTest, InvalidConfigsDoNotCompile) {
  // appended to a valid config that sets neither key
  const std::pair<std::string, std::string> cases[] = {
      {"segments", "2"},         // below the minimum of 4
      {"segments", "many"},      // not a number
      {"tension", "100"},        // both tension and pitch
      {"pick", "missing"},       // no such geom
      {"fingers", "missing"},    // no such geom
      {"fretactuator", "none"},  // no such actuator
      {"fret", "25"},            // above the maximum of 24
      {"rgba", "1 0 0"},         // needs four numbers
      {"peg", "missing"},        // no such joint
      {"bridge", "missing"},     // no such joint
      {"coupling", "1"},         // no bridge to couple to
      {"creep", "0.01 60"},      // needs ea
  };
  for (const auto& [key, value] : cases) {
    char error[1024] = {0};
    MjModelPtr m =
        LoadModelFromString(StringXml(BaseConfig(Config({{key, value}})), 1e-3),
                            error, sizeof(error));
    EXPECT_THAT(m.get(), IsNull()) << key << " = " << value;
    EXPECT_THAT(std::string_view(error), HasSubstr("mujoco.string"))
        << key << " = " << value;
  }
}

TEST_F(StringElementTest, CopyAndResetAreExact) {
  auto [m, d] = Load(StringXml(BaseConfig(Config({{"ea", "2e4"}})), 1e-4));
  ASSERT_THAT(m.get(), NotNull());
  std::vector<mjtNum> initial(d->plugin_state,
                              d->plugin_state + m->npluginstate);
  for (int i = 0; i < 200; ++i) mj_step(m.get(), d.get());
  MjDataPtr copy(mj_copyData(nullptr, m.get(), d.get()));
  for (int i = 0; i < 100; ++i) {
    mj_step(m.get(), d.get());
    mj_step(m.get(), copy.get());
  }
  for (int i = 0; i < m->npluginstate; ++i) {
    ASSERT_EQ(d->plugin_state[i], copy->plugin_state[i]) << "state " << i;
  }
  mj_resetData(m.get(), d.get());
  for (int i = 0; i < m->npluginstate; ++i) {
    ASSERT_EQ(d->plugin_state[i], initial[i]) << "state " << i;
  }
}

}  // namespace
}  // namespace mujoco
