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

#ifndef MUJOCO_PLUGIN_STRING_STRING_ELEMENT_H_
#define MUJOCO_PLUGIN_STRING_STRING_ELEMENT_H_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>
#include <mujoco/mjvisualize.h>

namespace mujoco::plugin::string_element {

// A vibrating string stretched between two sites (nut and saddle).
//
// The string is its own continuum model, not a chain of MuJoCo bodies. Two
// transverse polarizations u (along e_y, parallel to the plane given by the
// nut site's z axis) and w (along e_z) obey the stiff, lossy string equation
//
//   mu u_tt = T(t) u_xx - EI u_xxxx - 2 mu sigma0 u_t + 2 mu sigma1 u_txx + f
//
// with Kirchhoff-Carrier tension modulation T(t) = T0 + EA/(2L) int(u_x^2 +
// w_x^2) dx, simply supported ends, an explicit finite-difference scheme
// (Bilbao, Numerical Sound Synthesis, ch. 7) and its own sub-steps sized for
// stability every MuJoCo step, so the model timestep can be anything.
// The simulated domain runs from the fret (or the nut, when open) to the
// saddle on a uniform grid, so a fret is always an exact boundary node; when
// the fret changes the state is resampled onto the new grid (the fretting
// finger holds the nut side at rest). A pick geom pushes the string by penalty
// contact; the string pulls on the nut, fret, saddle and pick bodies.
//
// Stretch (optional, `peg` or `creep`): the static tension comes from the
// string's strain e = P / l - 1, where P is the path from the nut over the
// fingers and fret to the saddle plus `afterlength`, and l is the unstretched
// length of string in that path, which the peg joint shortens by winding
// postradius * angle / gear onto its post. `pitch` or `tension` give the tuning
// of the open string at qpos0. Linear density follows the stretch (mass is
// conserved), and the string pulls the peg back with torque T * postradius /
// gear. A new string creeps (standard linear solid): T = EA (e - creep e_v),
// with e_v relaxing toward e over the creep time and zero at reset, so it sags
// flat until it has been retuned and has settled.
//
// Body (optional, `bridge`): slide or hinge joints whose motion moves the
// saddle end along e_z by sum(coupling_k * (q_k - qpos0_k)), e.g. the normal
// modes of a soundboard; the string's force on the saddle along e_z drives
// them.
struct StringConfig {
  int segments = 120;      // grid segments N (N+1 nodes, anchors included)
  mjtNum mu = 0;           // linear density, kg/m (required)
  mjtNum tension = 0;      // static tension T0, N (or 0: derive from pitch)
  mjtNum pitch = 0;        // open-string fundamental (no stiffness), Hz
  mjtNum ea = 0;           // axial stiffness E*A, N (tension modulation)
  mjtNum ei = 0;           // bending stiffness E*I, N*m^2 (inharmonicity)
  mjtNum t60_low = 4;      // 60 dB decay time at the open fundamental, s
  mjtNum t60_high = 0.5;   // 60 dB decay time at f_high, s
  mjtNum f_high = 2000;    // Hz
  mjtNum pluck_pos = 0;    // initial pluck: fraction of length from saddle
  mjtNum pluck_amp = 0;    // initial pluck amplitude, m
  mjtNum pluck_angle = 0;  // initial pluck direction from e_y toward e_z, rad
  mjtNum fret = 0;         // fret used when there is no fret actuator
  mjtNum probe = 0.2;      // deflection sensor position, fraction from saddle
  mjtNum min_rate = 0;     // lower bound on the internal sample rate, Hz
  mjtNum radius = 0.0005;  // render radius, m
  // height of the open string above the fret crowns at fret 1 and at fret 12
  // (m), linear along the string
  mjtNum action1 = 0, action12 = 0;
  mjtNum gear = 1;             // knob turns per post turn of the peg joint
  mjtNum post_radius = 0.003;  // m, winding radius of the peg's post
  mjtNum afterlength = 0;      // m, string beyond nut and saddle that stretches
  mjtNum creep = 0;       // fraction of the stretch tension a new string loses
  mjtNum creep_time = 0;  // s, time constant of that loss
  float rgba[4] = {0.85f, 0.85f, 0.88f, 1.0f};
  std::string nut, saddle, pick, fret_actuator, peg;
  std::vector<std::string> fingers;  // geoms that can press the string
  std::vector<std::string> bridge;   // joints that move the saddle end
  std::vector<mjtNum> coupling;      // saddle motion per unit of each joint

  static bool FromModel(const mjModel* m, int instance, StringConfig* config);
};

// Per-mjData instance: config, resolved ids and scratch buffers.
class StringElement {
 public:
  // speaking length, tension, fundamental frequency, deflection, force on the
  // saddle along e_z
  static constexpr int kNumSensorData = 5;
  static void RegisterPlugin();

  static std::unique_ptr<StringElement> Create(const mjModel* m, int instance);
  StringElement(const StringConfig& config, int nut, int saddle, int pick,
                int fret_actuator, std::vector<int> fingers);

  static int StateSize(const mjModel* m, int instance);
  void Reset(mjtNum* state) const;
  void Advance(const mjModel* m, mjData* d, int instance);
  void ComputePassive(const mjModel* m, mjData* d, int instance) const;
  void ComputeSensor(const mjModel* m, mjData* d, int instance) const;
  void Visualize(const mjModel* m, const mjData* d, mjvScene* scn,
                 int instance) const;

  // Derived quantities for the current state (also used by tests).
  struct Frame {
    mjtNum p0[3], axis[3], ey[3], ez[3];  // nut, unit axis, transverse basis
    mjtNum length;                        // nut-saddle distance
  };
  bool GetFrame(const mjModel* m, const mjData* d, Frame* f) const;
  mjtNum FretFraction(const mjModel* m,
                      const mjData* d) const;  // target, from nut
  static mjtNum FretToFraction(mjtNum fret);   // 1 - 2^(-fret/12)

  static constexpr int kMaxFingers = 16;
  static constexpr int kMaxBridge = 64;

  // depth of the fret crowns below the open string at fraction x from the nut
  mjtNum CrownDepth(mjtNum x) const;

  // A finger pressing the open line: geom, position from the nut along the
  // string, and how far it pushes the string toward the fretboard (-e_z).
  struct Press {
    int geom;
    mjtNum x, depth;
  };

  // The string's static line from nut to saddle (x from the nut, z along e_z):
  // the nut, the fingers it passes under, the fret crown it rests on when
  // fretted, and the saddle. The dynamic part rides on this line from point
  // `start` (the crown, or the nut when open) to the saddle.
  struct Line {
    int count = 0, start = 0;
    std::array<mjtNum, kMaxFingers + 3> x, z;
    std::array<int, kMaxFingers + 3> geom;  // finger geom, or -1
    mjtNum At(mjtNum xq) const;             // z of the line at xq
  };
  int FindPresses(const mjModel* m, const mjData* d, const Frame& f,
                  Press* presses) const;
  mjtNum FingerFretFraction(const mjModel* m, const mjData* d, const Frame& f,
                            mjtNum current) const;  // 0 if none presses
  void StaticLine(const mjModel* m, const mjData* d, const Frame& f,
                  mjtNum start, Line* line) const;

  // Static quantities for the current configuration: the static line, the
  // tension it is held at, the linear density, the length the tension
  // modulation spreads over, and the saddle displacement along e_z.
  struct Statics {
    Line line;
    mjtNum tension = 0, mu = 0, stretch_length = 0, bridge = 0;
    mjtNum strain = 0;  // stretch model: P / l - 1
  };
  void GetStatics(const mjModel* m, const mjData* d, const Frame& f,
                  const mjtNum* state, Statics* s) const;
  mjtNum Tension(const Statics& s, const mjtNum* state,
                 mjtNum length) const;  // with tension modulation
  bool Stretches() const { return peg_ >= 0 || config_.creep > 0; }

 private:
  // state layout: [pick force (3), pick contact point (3), sample rate, domain
  // start, saddle displacement, creep strain, u, u_prev, w, w_prev]; u, w live
  // on N+1 nodes spanning [start * L, L] from the nut
  static constexpr int kPickForce = 0;
  static constexpr int kPickPoint = 3;
  static constexpr int kRate = 6;
  static constexpr int kStart = 7;
  static constexpr int kBridge = 8;
  static constexpr int kCreep = 9;
  static constexpr int kArrays = 10;
  int N() const { return config_.segments; }
  mjtNum* U(mjtNum* s) const { return s + kArrays; }
  mjtNum* Up(mjtNum* s) const { return s + kArrays + (N() + 1); }
  mjtNum* W(mjtNum* s) const { return s + kArrays + 2 * (N() + 1); }
  mjtNum* Wp(mjtNum* s) const { return s + kArrays + 3 * (N() + 1); }
  const mjtNum* U(const mjtNum* s) const { return s + kArrays; }
  const mjtNum* W(const mjtNum* s) const { return s + kArrays + 2 * (N() + 1); }
  void Shape(mjtNum start, mjtNum* u, mjtNum* w) const;  // pluck shape
  void Resample(mjtNum* state, mjtNum start);  // move the domain start
  void SetStep(mjtNum* state, mjtNum k, mjtNum h, mjtNum c2,
               mjtNum kappa2) const;  // change the sub-step

  StringConfig config_;
  int nut_, saddle_, pick_, fret_actuator_;
  std::vector<int> fingers_;
  int peg_ = -1;             // joint id
  std::vector<int> bridge_;  // joint ids
  mjtNum rest_length_ = 0;   // unstretched length in the path at qpos0, m
  mjtNum mu_rest_ = 0;       // unstretched linear density, kg/m
  std::vector<mjtNum> next_u_, next_w_, force_u_, force_w_, scratch_, line_w_;
  std::vector<mjtNum> lap_[2];
};

}  // namespace mujoco::plugin::string_element

#endif  // MUJOCO_PLUGIN_STRING_STRING_ELEMENT_H_
