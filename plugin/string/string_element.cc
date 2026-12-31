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

#include "string_element.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>

namespace mujoco::plugin::string_element {
namespace {

constexpr const char* kAttributes[] = {
    "nut",          "saddle",  "segments", "mu",    "tension",    "pitch",
    "ea",           "ei",      "t60",      "fhigh", "pluck",      "fret",
    "fretactuator", "probe",   "minrate",  "pick",  "radius",     "rgba",
    "action",       "fingers", "peg",      "gear",  "postradius", "afterlength",
    "creep",        "bridge",  "coupling"};

std::string Attr(const mjModel* m, int instance, const char* name) {
  const char* s = mj_getPluginConfig(m, instance, name);
  return s ? std::string(s) : std::string();
}

// parse a whitespace-separated list of numbers, false on junk
bool ParseNumbers(const std::string& s, std::vector<mjtNum>* out) {
  out->clear();
  std::istringstream in(s);
  double v;
  while (in >> v) out->push_back(v);
  return in.eof();
}

// read an optional attribute with nmin to nmax numbers in [lo, hi]
bool ReadNumbers(const mjModel* m, int instance, const char* name, int nmin,
                 int nmax, mjtNum lo, mjtNum hi, std::vector<mjtNum>* out) {
  std::string s = Attr(m, instance, name);
  if (!ParseNumbers(s, out) ||
      (!out->empty() && ((int)out->size() < nmin || (int)out->size() > nmax))) {
    mju_warning(
        "mujoco.string: attribute '%s' must have %d to %d numbers, got '%s'",
        name, nmin, nmax, s.c_str());
    return false;
  }
  for (mjtNum v : *out) {
    if (!(v >= lo && v <= hi)) {
      mju_warning("mujoco.string: attribute '%s' value %g outside [%g, %g]",
                  name, v, lo, hi);
      return false;
    }
  }
  return true;
}

bool ReadScalar(const mjModel* m, int instance, const char* name, mjtNum lo,
                mjtNum hi, mjtNum* value) {
  std::vector<mjtNum> v;
  if (!ReadNumbers(m, instance, name, 1, 1, lo, hi, &v)) return false;
  if (!v.empty()) *value = v[0];
  return true;
}

int ReadSegments(const mjModel* m, int instance) {
  std::vector<mjtNum> v;
  if (!ParseNumbers(Attr(m, instance, "segments"), &v) || v.size() != 1)
    return 120;
  return std::clamp((int)v[0], 4, 4096);
}

// 2*omega^2 / (c2 + sqrt(c2^2 + 4 kappa2 omega^2)): wavenumber^2 of a stiff
// string mode at angular frequency omega, written to avoid cancellation when
// kappa2 is small
mjtNum Xi(mjtNum omega, mjtNum c2, mjtNum kappa2) {
  return 2 * omega * omega /
         (c2 + std::sqrt(c2 * c2 + 4 * kappa2 * omega * omega));
}

// frequency-independent (sigma0) and dependent (sigma1) loss from two decay
// times
void Damping(mjtNum c2, mjtNum kappa2, mjtNum f_low, mjtNum f_high,
             mjtNum t60_low, mjtNum t60_high, mjtNum* sigma0, mjtNum* sigma1) {
  f_high = std::max(f_high, (mjtNum)1.5 * f_low);
  mjtNum x1 = Xi(2 * mjPI * f_low, c2, kappa2);
  mjtNum x2 = Xi(2 * mjPI * f_high, c2, kappa2);
  // a 60 dB (1000x) amplitude decay in t60 means a decay rate of 3 ln(10) / t60
  mjtNum scale = 3 * std::log(10.0) / (x2 - x1);
  *sigma0 = std::max((mjtNum)0, scale * (x2 / t60_low - x1 / t60_high));
  *sigma1 = std::max((mjtNum)0, scale * (1 / t60_high - 1 / t60_low));
}

// largest time step k with h >= h_min(k) (stability of the explicit scheme):
// (h^2 c2 + 4 kappa2) k^2 + 4 h^2 sigma1 k - h^4 <= 0
mjtNum MaxStableStep(mjtNum h, mjtNum c2, mjtNum kappa2, mjtNum sigma1) {
  mjtNum q = h * h;
  mjtNum a = q * c2 + 4 * kappa2;
  return (-2 * q * sigma1 +
          std::sqrt(4 * q * q * sigma1 * sigma1 + a * q * q)) /
         a;
}

// world position of a site in the reference configuration qpos0, where every
// body frame is the one given in the model
void ReferenceSitePos(const mjModel* m, int site, mjtNum pos[3]) {
  mju_copy3(pos, m->site_pos + 3 * site);
  for (int b = m->site_bodyid[site]; b > 0; b = m->body_parentid[b]) {
    mjtNum rotated[3];
    mju_rotVecQuat(rotated, pos, m->body_quat + 4 * b);
    mju_add3(pos, rotated, m->body_pos + 3 * b);
  }
}

// static tension of a string tuned to `pitch` over `length`, or `tension`
mjtNum TunedTension(const StringConfig& c, mjtNum length) {
  if (c.tension > 0) return c.tension;
  mjtNum speed = 2 * length * c.pitch;  // wave speed of the tuned open string
  return c.mu * speed * speed;
}

// closest points between segments [a0, a1] and [b0, b1] at a0 + s (a1 - a0), b0
// + t (b1 - b0) (Ericson, Real-Time Collision Detection, 5.1.9)
void ClosestPoints(const mjtNum a0[3], const mjtNum a1[3], const mjtNum b0[3],
                   const mjtNum b1[3], mjtNum* s, mjtNum* t) {
  mjtNum d1[3], d2[3], r[3];
  mju_sub3(d1, a1, a0);
  mju_sub3(d2, b1, b0);
  mju_sub3(r, a0, b0);
  mjtNum a = mju_dot3(d1, d1), e = mju_dot3(d2, d2), f = mju_dot3(d2, r);
  *s = *t = 0;
  if (a <= mjMINVAL && e <= mjMINVAL) return;
  if (a <= mjMINVAL) {
    *t = std::clamp(f / e, (mjtNum)0, (mjtNum)1);
    return;
  }
  mjtNum c = mju_dot3(d1, r);
  if (e <= mjMINVAL) {
    *s = std::clamp(-c / a, (mjtNum)0, (mjtNum)1);
    return;
  }
  mjtNum b = mju_dot3(d1, d2), denom = a * e - b * b;
  *s = denom > mjMINVAL
           ? std::clamp((b * f - c * e) / denom, (mjtNum)0, (mjtNum)1)
           : 0;
  *t = (b * *s + f) / e;
  if (*t < 0) {
    *t = 0;
    *s = std::clamp(-c / a, (mjtNum)0, (mjtNum)1);
  } else if (*t > 1) {
    *t = 1;
    *s = std::clamp((b - c) / a, (mjtNum)0, (mjtNum)1);
  }
}

}  // namespace

bool StringConfig::FromModel(const mjModel* m, int instance, StringConfig* c) {
  c->nut = Attr(m, instance, "nut");
  c->saddle = Attr(m, instance, "saddle");
  c->pick = Attr(m, instance, "pick");
  c->fret_actuator = Attr(m, instance, "fretactuator");
  c->peg = Attr(m, instance, "peg");
  std::istringstream fingers(Attr(m, instance, "fingers"));
  for (std::string name; fingers >> name;) c->fingers.push_back(name);
  std::istringstream bridge(Attr(m, instance, "bridge"));
  for (std::string name; bridge >> name;) c->bridge.push_back(name);
  if (c->nut.empty() || c->saddle.empty()) {
    mju_warning("mujoco.string: 'nut' and 'saddle' sites are required");
    return false;
  }
  c->segments = ReadSegments(m, instance);
  mjtNum segments;
  if (!ReadScalar(m, instance, "segments", 4, 4096, &segments) ||
      !ReadScalar(m, instance, "mu", 0, 1e3, &c->mu) ||
      !ReadScalar(m, instance, "tension", 0, 1e7, &c->tension) ||
      !ReadScalar(m, instance, "pitch", 0, 1e5, &c->pitch) ||
      !ReadScalar(m, instance, "ea", 0, 1e12, &c->ea) ||
      !ReadScalar(m, instance, "ei", 0, 1e6, &c->ei) ||
      !ReadScalar(m, instance, "fhigh", 1, 1e6, &c->f_high) ||
      !ReadScalar(m, instance, "fret", 0, 24, &c->fret) ||
      !ReadScalar(m, instance, "probe", 1e-6, 1 - 1e-6, &c->probe) ||
      !ReadScalar(m, instance, "minrate", 0, 1e9, &c->min_rate) ||
      !ReadScalar(m, instance, "radius", 0, 1, &c->radius) ||
      !ReadScalar(m, instance, "gear", 1e-3, 1e3, &c->gear) ||
      !ReadScalar(m, instance, "postradius", 1e-5, 1, &c->post_radius) ||
      !ReadScalar(m, instance, "afterlength", 0, 1e3, &c->afterlength)) {
    return false;
  }
  if (c->mu <= 0) {
    mju_warning("mujoco.string: 'mu' (linear density, kg/m) must be positive");
    return false;
  }
  if ((c->tension > 0) == (c->pitch > 0)) {
    mju_warning(
        "mujoco.string: give exactly one of 'tension' (N) or 'pitch' (Hz)");
    return false;
  }
  std::vector<mjtNum> v;
  if (!ReadNumbers(m, instance, "t60", 2, 2, 1e-4, 1e4, &v)) return false;
  if (!v.empty()) {
    c->t60_low = v[0];
    c->t60_high = v[1];
  }
  if (!ReadNumbers(m, instance, "pluck", 2, 3, -1e3, 1e3, &v)) return false;
  if (!v.empty()) {
    if (!(v[0] > 0 && v[0] < 1) || v[1] < 0) {
      mju_warning(
          "mujoco.string: 'pluck' is 'position (0..1 from saddle) amplitude "
          "[angle]'");
      return false;
    }
    c->pluck_pos = v[0];
    c->pluck_amp = v[1];
    c->pluck_angle = v.size() > 2 ? v[2] * mjPI / 180 : 0;
  }
  if (!ReadNumbers(m, instance, "action", 1, 2, 0, 0.1, &v)) return false;
  if (!v.empty()) {
    c->action1 = v[0];
    c->action12 = v.back();
  }
  if (!ReadNumbers(m, instance, "rgba", 4, 4, 0, 1, &v)) return false;
  for (int i = 0; i < (int)v.size(); ++i) c->rgba[i] = (float)v[i];
  if (!ReadNumbers(m, instance, "creep", 2, 2, 0, 1e9, &v)) return false;
  if (!v.empty()) {
    if (!(v[0] < 1) || !(v[1] > 0)) {
      mju_warning(
          "mujoco.string: 'creep' is 'fraction (0..1) time (s, positive)'");
      return false;
    }
    c->creep = v[0];
    c->creep_time = v[1];
  }
  if ((int)c->bridge.size() > StringElement::kMaxBridge) {
    mju_warning("mujoco.string: at most %d bridge joints",
                StringElement::kMaxBridge);
    return false;
  }
  if (!ReadNumbers(m, instance, "coupling", 1, StringElement::kMaxBridge, -1e3,
                   1e3, &c->coupling)) {
    return false;
  }
  if (c->coupling.empty()) c->coupling.assign(c->bridge.size(), 1);
  if (c->coupling.size() != c->bridge.size()) {
    mju_warning("mujoco.string: 'coupling' needs one number per bridge joint");
    return false;
  }
  if ((!c->peg.empty() || c->creep > 0) && c->ea <= 0) {
    mju_warning(
        "mujoco.string: 'peg' and 'creep' need the axial stiffness 'ea'");
    return false;
  }
  return true;
}

std::unique_ptr<StringElement> StringElement::Create(const mjModel* m,
                                                     int instance) {
  StringConfig c;
  if (!StringConfig::FromModel(m, instance, &c)) return nullptr;
  int nut = mj_name2id(m, mjOBJ_SITE, c.nut.c_str());
  int saddle = mj_name2id(m, mjOBJ_SITE, c.saddle.c_str());
  if (nut < 0 || saddle < 0) {
    mju_warning("mujoco.string: site '%s' not found",
                nut < 0 ? c.nut.c_str() : c.saddle.c_str());
    return nullptr;
  }
  int pick = -1;
  if (!c.pick.empty()) {
    pick = mj_name2id(m, mjOBJ_GEOM, c.pick.c_str());
    if (pick < 0 || (m->geom_type[pick] != mjGEOM_SPHERE &&
                     m->geom_type[pick] != mjGEOM_CAPSULE)) {
      mju_warning("mujoco.string: pick '%s' must name a sphere or capsule geom",
                  c.pick.c_str());
      return nullptr;
    }
  }
  int fret_actuator = -1;
  if (!c.fret_actuator.empty()) {
    fret_actuator = mj_name2id(m, mjOBJ_ACTUATOR, c.fret_actuator.c_str());
    if (fret_actuator < 0) {
      mju_warning("mujoco.string: actuator '%s' not found",
                  c.fret_actuator.c_str());
      return nullptr;
    }
  }
  if ((int)c.fingers.size() > kMaxFingers) {
    mju_warning("mujoco.string: at most %d fingers", kMaxFingers);
    return nullptr;
  }
  std::vector<int> fingers;
  for (const std::string& name : c.fingers) {
    int g = mj_name2id(m, mjOBJ_GEOM, name.c_str());
    if (g < 0 || (m->geom_type[g] != mjGEOM_SPHERE &&
                  m->geom_type[g] != mjGEOM_CAPSULE)) {
      mju_warning(
          "mujoco.string: finger '%s' must name a sphere or capsule geom",
          name.c_str());
      return nullptr;
    }
    fingers.push_back(g);
  }
  auto element = std::make_unique<StringElement>(
      c, nut, saddle, pick, fret_actuator, std::move(fingers));
  if (!c.peg.empty()) {
    element->peg_ = mj_name2id(m, mjOBJ_JOINT, c.peg.c_str());
    if (element->peg_ < 0 || m->jnt_type[element->peg_] != mjJNT_HINGE) {
      mju_warning("mujoco.string: peg '%s' must name a hinge joint",
                  c.peg.c_str());
      return nullptr;
    }
  }
  for (const std::string& name : c.bridge) {
    int j = mj_name2id(m, mjOBJ_JOINT, name.c_str());
    if (j < 0 ||
        (m->jnt_type[j] != mjJNT_SLIDE && m->jnt_type[j] != mjJNT_HINGE)) {
      mju_warning(
          "mujoco.string: bridge joint '%s' must name a slide or hinge joint",
          name.c_str());
      return nullptr;
    }
    element->bridge_.push_back(j);
  }

  // stretch model: the unstretched length of string in the path, from the
  // tuning of the open string at qpos0, and the unstretched linear density
  if (element->Stretches()) {
    mjtNum p0[3], p1[3];
    ReferenceSitePos(m, nut, p0);
    ReferenceSitePos(m, saddle, p1);
    const mjtNum length = mju_dist3(p0, p1), path = length + c.afterlength;
    const mjtNum strain = TunedTension(c, length) / c.ea;
    element->rest_length_ = path / (1 + strain);
    element->mu_rest_ = c.mu * (1 + strain);
  }
  return element;
}

StringElement::StringElement(const StringConfig& config, int nut, int saddle,
                             int pick, int fret_actuator,
                             std::vector<int> fingers)
    : config_(config),
      nut_(nut),
      saddle_(saddle),
      pick_(pick),
      fret_actuator_(fret_actuator),
      fingers_(std::move(fingers)),
      next_u_(config.segments + 1),
      next_w_(config.segments + 1),
      force_u_(config.segments + 1),
      force_w_(config.segments + 1),
      scratch_(config.segments + 1),
      line_w_(config.segments + 1),
      lap_{std::vector<mjtNum>(config.segments + 1),
           std::vector<mjtNum>(config.segments + 1)} {}

int StringElement::StateSize(const mjModel* m, int instance) {
  return kArrays + 4 * (ReadSegments(m, instance) + 1);
}

mjtNum StringElement::FretToFraction(mjtNum fret) {
  fret = std::clamp(fret, (mjtNum)0, (mjtNum)24);
  return fret > 1e-9 ? 1 - std::pow(2.0, -fret / 12) : 0;
}

mjtNum StringElement::CrownDepth(mjtNum x) const {
  const mjtNum x1 = FretToFraction(1);
  const mjtNum a = config_.action1 +
                   (config_.action12 - config_.action1) * (x - x1) / (0.5 - x1);
  return std::max((mjtNum)0, a);
}

mjtNum StringElement::FretFraction(const mjModel* m, const mjData* d) const {
  return FretToFraction(fret_actuator_ >= 0 ? d->ctrl[fret_actuator_]
                                            : config_.fret);
}

void StringElement::Shape(mjtNum start, mjtNum* u, mjtNum* w) const {
  // pluck point as a fraction of the speaking length, measured from the fret
  mjtNum xp = 1 - config_.pluck_pos / (1 - start);
  if (xp <= 1e-9) return;
  mjtNum au = config_.pluck_amp * std::cos(config_.pluck_angle);
  mjtNum aw = config_.pluck_amp * std::sin(config_.pluck_angle);
  for (int l = 0; l <= N(); ++l) {
    mjtNum x = (mjtNum)l / N();
    mjtNum s = x <= xp ? x / xp : (1 - x) / (1 - xp);
    u[l] = au * s;
    w[l] = aw * s;
  }
}

void StringElement::Reset(mjtNum* state) const {
  mju_zero(state, kArrays + 4 * (N() + 1));
  state[kStart] = FretToFraction(config_.fret);
  if (config_.pluck_amp > 0) {
    Shape(state[kStart], U(state), W(state));
    mju_copy(Up(state), U(state), N() + 1);
    mju_copy(Wp(state), W(state), N() + 1);
  }
}

void StringElement::Resample(mjtNum* state, mjtNum start) {
  // cubic interpolation of each array from grid [old, 1] onto grid [start, 1];
  // the part of the new domain that was on the nut side of the old fret starts
  // at rest
  const int n = N();
  const mjtNum old = state[kStart];
  for (mjtNum* a : {U(state), Up(state), W(state), Wp(state)}) {
    auto at = [&](int i) {  // odd about the ends (the saddle end may move)
      return i <= 0 ? -a[-i] : (i >= n ? 2 * a[n] - a[2 * n - i] : a[i]);
    };
    for (int l = 0; l <= n; ++l) {
      mjtNum x =
          start + (1 - start) * l / n;       // fraction of length from the nut
      mjtNum q = (x - old) / (1 - old) * n;  // position on the old grid
      if (q <= 0 || l == n) {
        scratch_[l] = l == n ? a[n] : 0;
        continue;
      }
      int j = std::min((int)q, n - 1);
      mjtNum t = q - j;
      mjtNum p0 = at(j - 1), p1 = at(j), p2 = at(j + 1), p3 = at(j + 2);
      scratch_[l] = p1 + 0.5 * t *
                             (p2 - p0 +
                              t * (2 * p0 - 5 * p1 + 4 * p2 - p3 +
                                   t * (3 * (p1 - p2) + p3 - p0)));
    }

    // the finger brings the string to rest at the new fret: take out the static
    // shape of a string held there (a ramp), so no jump is left at the fret
    const mjtNum held = scratch_[0];
    for (int l = 0; l <= n; ++l) a[l] = scratch_[l] - held * (n - l) / n;
  }
  state[kStart] = start;
}

void StringElement::SetStep(mjtNum* state, mjtNum k, mjtNum h, mjtNum c2,
                            mjtNum kappa2) const {
  // u(t - k) from u(t - k_old), u(t) and the string's acceleration at t, so
  // that a new sub-step does not change the velocity
  const int n = N();
  const mjtNum rate = 1 / k;
  if (state[kRate] > 0 && state[kRate] != rate) {
    const mjtNum k_old = 1 / state[kRate], ratio = k / k_old;
    const mjtNum half = 0.5 * k * (k_old - k);
    for (const auto& [u, up] :
         {std::pair(U(state), Up(state)), std::pair(W(state), Wp(state))}) {
      for (int l = 1; l < n; ++l) {
        mjtNum um2 = l >= 2 ? u[l - 2] : -u[l];  // simply supported ghosts
        mjtNum up2 = l <= n - 2 ? u[l + 2] : 2 * u[n] - u[l];
        mjtNum d2 = u[l + 1] - 2 * u[l] + u[l - 1];
        mjtNum d4 = up2 - 4 * u[l + 1] + 6 * u[l] - 4 * u[l - 1] + um2;
        mjtNum acc = (c2 * d2 - kappa2 * d4 / (h * h)) / (h * h);
        up[l] = u[l] - ratio * (u[l] - up[l]) - half * acc;
      }
    }
  }
  state[kRate] = rate;
}

bool StringElement::GetFrame(const mjModel* m, const mjData* d,
                             Frame* f) const {
  const mjtNum* p0 = d->site_xpos + 3 * nut_;
  const mjtNum* p1 = d->site_xpos + 3 * saddle_;
  mju_copy3(f->p0, p0);
  mju_sub3(f->axis, p1, p0);
  f->length = mju_normalize3(f->axis);
  if (f->length < mjMINVAL) return false;

  // e_z: the nut site's z axis made orthogonal to the string; e_y = e_z x axis
  const mjtNum* R = d->site_xmat + 9 * nut_;
  for (int col : {2, 1}) {
    mjtNum ref[3] = {R[col], R[3 + col], R[6 + col]};
    mju_addScl3(f->ez, ref, f->axis, -mju_dot3(ref, f->axis));
    if (mju_norm3(f->ez) > 1e-6) break;
  }
  mju_normalize3(f->ez);
  mju_cross(f->ey, f->ez, f->axis);
  return true;
}

mjtNum StringElement::Line::At(mjtNum xq) const {
  for (int j = 0; j + 1 < count; ++j) {
    if (xq <= x[j + 1] || j + 2 == count) {
      mjtNum span = x[j + 1] - x[j];
      mjtNum a = span > mjMINVAL ? (xq - x[j]) / span : 0;
      return z[j] + std::clamp(a, (mjtNum)0, (mjtNum)1) * (z[j + 1] - z[j]);
    }
  }
  return 0;
}

int StringElement::FindPresses(const mjModel* m, const mjData* d,
                               const Frame& f, Press* presses) const {
  int count = 0;
  const mjtNum line0[3] = {0, 0, 0}, line1[3] = {f.length, 0, 0};
  for (int g : fingers_) {
    const mjtNum* size = m->geom_size + 3 * g;
    const mjtNum* R = d->geom_xmat + 9 * g;
    const mjtNum half = m->geom_type[g] == mjGEOM_CAPSULE ? size[1] : 0;
    mjtNum ends[2][3];  // the finger's axis in string coordinates
    for (int e = 0; e < 2; ++e) {
      mjtNum rel[3];
      mju_sub3(rel, d->geom_xpos + 3 * g, f.p0);
      for (int i = 0; i < 3; ++i) rel[i] += (e ? half : -half) * R[3 * i + 2];
      ends[e][0] = mju_dot3(rel, f.axis);
      ends[e][1] = mju_dot3(rel, f.ey);
      ends[e][2] = mju_dot3(rel, f.ez);
    }
    mjtNum s, t, q[3];
    ClosestPoints(line0, line1, ends[0], ends[1], &s, &t);
    for (int i = 0; i < 3; ++i)
      q[i] = ends[0][i] + t * (ends[1][i] - ends[0][i]);

    // a finger above the fret crowns pushes the string down until it clears
    // the finger's lower surface (cross-section through the closest point)
    const mjtNum reach = size[0] + config_.radius;
    if (q[2] <= -CrownDepth(q[0] / f.length) || std::abs(q[1]) >= reach) {
      continue;  // not above the string, or inside the fretboard
    }
    const mjtNum depth = std::sqrt(reach * reach - q[1] * q[1]) - q[2];
    if (depth <= 0 || q[0] <= 0 || q[0] >= f.length) continue;
    presses[count++] = {g, q[0], depth};
  }
  return count;
}

mjtNum StringElement::FingerFretFraction(const mjModel* m, const mjData* d,
                                         const Frame& f, mjtNum current) const {
  Press presses[kMaxFingers];
  const int count = FindPresses(m, d, f, presses);
  mjtNum best = 0;
  for (int i = 0; i < count; ++i) {
    // the next fret toward the saddle
    const mjtNum x = presses[i].x;
    int fret = (int)std::floor(12 * std::log2(f.length / (f.length - x))) + 1;
    if (FretToFraction(fret) * f.length <= x) ++fret;
    if (fret > 24) continue;
    const mjtNum fraction = FretToFraction(fret);
    const mjtNum xc = fraction * f.length;

    // fretted once the string from the finger to the saddle passes below the
    // crown; a fret already held releases a little later (no chatter)
    mjtNum need = CrownDepth(fraction) * (f.length - x) / (f.length - xc);
    if (fraction == current) need *= 0.98;
    if (presses[i].depth >= need) best = std::max(best, fraction);
  }
  return best;
}

void StringElement::StaticLine(const mjModel* m, const mjData* d,
                               const Frame& f, mjtNum start, Line* line) const {
  // taut line from the nut to the crown it rests on (or to the saddle when
  // open), passing under the fingers: the lower convex hull of those points
  const bool fretted = start > 0;
  const mjtNum x_end = fretted ? start * f.length : f.length;
  const mjtNum z_end = fretted ? -CrownDepth(start) : 0;
  Press presses[kMaxFingers];
  const int count = FindPresses(m, d, f, presses);
  for (int i = 1; i < count; ++i) {  // sort by position along the string
    for (int j = i; j > 0 && presses[j].x < presses[j - 1].x; --j) {
      std::swap(presses[j], presses[j - 1]);
    }
  }
  line->count = 0;
  auto add = [&](mjtNum x, mjtNum z, int geom) {
    int& c = line->count;
    while (c >= 2 &&
           (line->x[c - 1] - line->x[c - 2]) * (z - line->z[c - 2]) -
                   (line->z[c - 1] - line->z[c - 2]) * (x - line->x[c - 2]) <=
               0) {
      --c;
    }
    line->x[c] = x;
    line->z[c] = z;
    line->geom[c] = geom;
    ++c;
  };
  add(0, 0, -1);
  for (int i = 0; i < count; ++i) {
    if (presses[i].x < x_end)
      add(presses[i].x, -presses[i].depth, presses[i].geom);
  }
  add(x_end, z_end, -1);
  line->start = fretted ? line->count - 1 : 0;
  if (fretted) {
    line->x[line->count] = f.length;
    line->z[line->count] = 0;
    line->geom[line->count++] = -1;
  }
}

void StringElement::GetStatics(const mjModel* m, const mjData* d,
                               const Frame& f, const mjtNum* state,
                               Statics* s) const {
  StaticLine(m, d, f, state[kStart], &s->line);
  s->bridge = 0;
  for (int k = 0; k < (int)bridge_.size(); ++k) {
    const int adr = m->jnt_qposadr[bridge_[k]];
    s->bridge += config_.coupling[k] * (d->qpos[adr] - m->qpos0[adr]);
  }
  if (!Stretches()) {
    s->tension = TunedTension(config_, f.length);
    s->mu = config_.mu;
    s->stretch_length = f.length + config_.afterlength;
    s->strain = 0;
    return;
  }

  // path over the static line, and the string left in it by the peg
  mjtNum path = config_.afterlength;
  for (int j = 1; j < s->line.count; ++j) {
    path += std::hypot(s->line.x[j] - s->line.x[j - 1],
                       s->line.z[j] - s->line.z[j - 1]);
  }
  mjtNum rest = rest_length_;
  if (peg_ >= 0) {
    const int adr = m->jnt_qposadr[peg_];
    rest -= config_.post_radius * (d->qpos[adr] - m->qpos0[adr]) / config_.gear;
  }
  rest = std::max(rest, (mjtNum)1e-3 * rest_length_);
  s->strain = path / rest - 1;
  s->tension = std::max(
      (mjtNum)0, config_.ea * (s->strain - config_.creep * state[kCreep]));
  s->mu = mu_rest_ * rest / path;
  s->stretch_length = rest;
}

mjtNum StringElement::Tension(const Statics& s, const mjtNum* state,
                              mjtNum length) const {
  if (config_.ea <= 0) return s.tension;
  const mjtNum* u = U(state);
  const mjtNum* w = W(state);
  mjtNum sum = 0;
  for (int l = 0; l < N(); ++l) {
    mjtNum du = u[l + 1] - u[l], dw = w[l + 1] - w[l];
    sum += du * du + dw * dw;
  }
  // T0 + EA/(2l) * integral of slope^2 over the speaking part (h = Ls/N), with
  // the extra stretch shared by the whole string l
  mjtNum speaking = length * (1 - state[kStart]);
  return s.tension + config_.ea * N() * sum / (2 * s.stretch_length * speaking);
}

void StringElement::Advance(const mjModel* m, mjData* d, int instance) {
  mjtNum* state = d->plugin_state + m->plugin_stateadr[instance];
  Frame f;
  if (!GetFrame(m, d, &f)) return;
  const int n = N();
  const mjtNum length = f.length;

  // move the domain to the current fret: the highest of the fret actuator's
  // and the fingers'
  mjtNum start = FretFraction(m, d);
  if (!fingers_.empty()) {
    start = std::max(start, FingerFretFraction(m, d, f, state[kStart]));
  }
  if (start != state[kStart]) Resample(state, start);
  const mjtNum x0 = start * length;  // fret position from the nut
  const mjtNum h = length * (1 - start) / n;

  // static line under the dynamic part (pressed onto the crown, or kinked by
  // fingers that touch an open string), tension, density and saddle motion
  Statics st;
  GetStatics(m, d, f, state, &st);
  const mjtNum dt = m->opt.timestep;
  if (config_.creep > 0) {  // the creep strain relaxes toward the strain
    state[kCreep] +=
        (st.strain - state[kCreep]) * (1 - std::exp(-dt / config_.creep_time));
  }
  const mjtNum mu = st.mu, t0 = st.tension;
  const mjtNum bridge0 = state[kBridge], bridge1 = st.bridge;
  state[kBridge] = bridge1;
  if (t0 <= 0) {  // slack: it hangs still and the pick passes through
    mju_zero(state + kPickForce, 3);
    return;
  }
  if (!fingers_.empty() || config_.action1 > 0 || config_.action12 > 0) {
    for (int l = 0; l <= n; ++l) line_w_[l] = st.line.At(x0 + l * h);
  } else {
    std::fill(line_w_.begin(), line_w_.end(), 0);
  }

  // loss from the open string's decay times (wood and air losses do not change
  // with fret)
  const mjtNum kappa2 = config_.ei / mu;
  mjtNum sigma0, sigma1;
  Damping(t0 / mu, kappa2, std::sqrt(t0 / mu) / (2 * length), config_.f_high,
          config_.t60_low, config_.t60_high, &sigma0, &sigma1);

  // pick axis segment in grid coordinates (x from the fret, y and z
  // transverse); a sphere is a capsule of zero length
  mjtNum pick[2][3] = {{0, 0, 0}, {0, 0, 0}}, pick_r = 0, pick_lo = 0,
         pick_hi = 0;
  if (pick_ >= 0) {
    const mjtNum* size = m->geom_size + 3 * pick_;
    const mjtNum* R = d->geom_xmat + 9 * pick_;
    mjtNum half = m->geom_type[pick_] == mjGEOM_CAPSULE ? size[1] : 0;
    for (int e = 0; e < 2; ++e) {
      mjtNum rel[3], sign = e ? 1 : -1;
      mju_sub3(rel, d->geom_xpos + 3 * pick_, f.p0);
      for (int i = 0; i < 3; ++i) rel[i] += sign * half * R[3 * i + 2];
      pick[e][0] = mju_dot3(rel, f.axis) - x0;
      pick[e][1] = mju_dot3(rel, f.ey);
      pick[e][2] = mju_dot3(rel, f.ez);
    }
    pick_r = size[0] + config_.radius;
    pick_lo = std::min(pick[0][0], pick[1][0]) - pick_r;
    pick_hi = std::max(pick[0][0], pick[1][0]) + pick_r;
  }
  const mjtNum node_mass = mu * h;

  // sub-steps: stable for the static tension with headroom for pick contact;
  // tension modulation does not need any (see below)
  mjtNum kmax = MaxStableStep(h, 1.1 * t0 / mu, kappa2, sigma1);
  if (pick_ >= 0) kmax /= 1.15;
  if (config_.min_rate > 0) kmax = std::min(kmax, 1 / config_.min_rate);
  const int nsub = std::max(1, (int)std::ceil(dt / kmax - 1e-9));
  const mjtNum k = dt / nsub;
  W(state)[n] = bridge0;  // the saddle end follows the bridge
  SetStep(state, k, h, Tension(st, state, length) / mu, kappa2);

  const mjtNum kc = 0.5 * node_mass / (k * k);  // penalty stiffness per node
  const mjtNum gamma = k * k / (mu * h * h);    // tension to grid units
  const mjtNum lambda2 = gamma * t0;
  const mjtNum mu2 = kappa2 * k * k / (h * h * h * h);
  const mjtNum s0k = sigma0 * k;
  const mjtNum s1 = 2 * sigma1 * k / (h * h);
  const mjtNum beta = config_.ea / (2 * st.stretch_length * h);
  const mjtNum force_scale = k * k / node_mass;
  mjtNum pick_fy = 0, pick_fz = 0, pick_point[3] = {0, 0, 0}, pick_weight = 0;

  mjtNum* pols[2][3] = {{U(state), Up(state), next_u_.data()},
                        {W(state), Wp(state), next_w_.data()}};
  mjtNum* forces[2] = {force_u_.data(), force_w_.data()};

  for (int sub = 0; sub < nsub; ++sub) {
    // pick contact: penalty force between each nearby string segment and the
    // pick axis
    std::fill(force_u_.begin(), force_u_.end(), 0);
    std::fill(force_w_.begin(), force_w_.end(), 0);
    if (pick_ >= 0 && pick_lo < n * h && pick_hi > 0) {
      const mjtNum* u = U(state);
      const mjtNum* w = W(state);
      int lo = std::max(0, (int)std::floor(pick_lo / h) - 1);
      int hi = std::min(n - 1, (int)std::ceil(pick_hi / h));
      for (int l = lo; l <= hi; ++l) {
        mjtNum a[3] = {l * h, u[l], w[l] + line_w_[l]};
        mjtNum b[3] = {(l + 1) * h, u[l + 1], w[l + 1] + line_w_[l + 1]};
        mjtNum s, t, diff[3],
            on_pick[3];  // diff: string point minus pick point
        ClosestPoints(a, b, pick[0], pick[1], &s, &t);
        for (int i = 0; i < 3; ++i) {
          on_pick[i] = pick[0][i] + t * (pick[1][i] - pick[0][i]);
          diff[i] = a[i] + s * (b[i] - a[i]) - on_pick[i];
        }
        mjtNum dist = mju_norm3(diff);
        if (dist >= pick_r || dist < mjMINVAL) continue;
        mjtNum fy = kc * (pick_r - dist) * diff[1] / dist;
        mjtNum fz = kc * (pick_r - dist) * diff[2] / dist;
        force_u_[l] += (1 - s) * fy;
        force_u_[l + 1] += s * fy;
        force_w_[l] += (1 - s) * fz;
        force_w_[l + 1] += s * fz;
        pick_fy += fy;
        pick_fz += fz;
        mjtNum weight = std::sqrt(fy * fy + fz * fz);
        mju_addToScl3(pick_point, on_pick, weight);
        pick_weight += weight;
      }
    }

    // everything but the tension modulation, in next; the Laplacian of u in lap
    mjtNum vv = 0, vr = 0, vp = 0;  // products of lap with lap, next and u_prev
    for (int p = 0; p < 2; ++p) {
      const mjtNum* u = pols[p][0];
      const mjtNum* up = pols[p][1];
      mjtNum* next = pols[p][2];
      mjtNum* lap = lap_[p].data();
      const mjtNum* force = forces[p];
      auto update = [&](int l, mjtNum um2, mjtNum up2) {
        mjtNum um1 = u[l - 1], up1 = u[l + 1];
        mjtNum d2 = up1 - 2 * u[l] + um1;
        mjtNum d2p = up[l + 1] - 2 * up[l] + up[l - 1];
        mjtNum d4 = up2 - 4 * up1 + 6 * u[l] - 4 * um1 + um2;
        lap[l] = d2;
        next[l] = 2 * u[l] - (1 - s0k) * up[l] + lambda2 * d2 - mu2 * d4 +
                  s1 * (d2 - d2p) + force_scale * force[l];
      };
      update(1, -u[1], u[3]);  // simply supported ghosts
      for (int l = 2; l <= n - 2; ++l) update(l, u[l - 2], u[l + 2]);
      update(n - 1, u[n - 3], 2 * u[n] - u[n - 1]);
      if (beta > 0) {
        vv += mju_dot(lap + 1, lap + 1, n - 1);
        vr += mju_dot(lap + 1, next + 1, n - 1);
        vp += mju_dot(lap + 1, up + 1, n - 1);
      }
    }

    // tension modulation with the stretch taken between u and the average of
    // the next and previous steps: this conserves energy at any amplitude, and
    // is linear in the unknown extra tension
    const mjtNum extra = -0.5 * beta * (vr / (1 + s0k) + vp) /
                         (1 + 0.5 * beta * gamma * vv / (1 + s0k));
    const mjtNum scale = 1 / (1 + s0k);
    for (int p = 0; p < 2; ++p) {
      const mjtNum* lap = lap_[p].data();
      mjtNum* u = pols[p][0];
      mjtNum* next = pols[p][2];
      for (int l = 1; l < n; ++l) {
        next[l] = scale * (next[l] + gamma * extra * lap[l]);
      }
      next[0] = 0;
      next[n] = p ? bridge0 + (bridge1 - bridge0) * (sub + 1) / nsub : 0;
      mju_copy(pols[p][1], u, n + 1);
      mju_copy(u, next, n + 1);
    }
  }

  // average reaction of the string on the pick over this step, and where it
  // acts
  for (int i = 0; i < 3; ++i) {
    state[kPickForce + i] = -(pick_fy * f.ey[i] + pick_fz * f.ez[i]) / nsub;
  }
  if (pick_weight > 0) {
    mju_scl3(pick_point, pick_point, 1 / pick_weight);
    for (int i = 0; i < 3; ++i) {
      state[kPickPoint + i] = f.p0[i] + (x0 + pick_point[0]) * f.axis[i] +
                              pick_point[1] * f.ey[i] + pick_point[2] * f.ez[i];
    }
  } else if (pick_ >= 0) {
    mju_copy3(state + kPickPoint, d->geom_xpos + 3 * pick_);
  }
}

void StringElement::ComputePassive(const mjModel* m, mjData* d,
                                   int instance) const {
  const mjtNum* state = d->plugin_state + m->plugin_stateadr[instance];
  Frame f;
  if (!GetFrame(m, d, &f)) return;
  const int n = N();
  const mjtNum start = state[kStart];
  const mjtNum x0 = start * f.length, h = f.length * (1 - start) / n;
  Statics st;
  GetStatics(m, d, f, state, &st);
  const mjtNum tension = Tension(st, state, f.length);
  const mjtNum* u = U(state);
  const mjtNum* w = W(state);
  const mjtNum zero[3] = {0, 0, 0};
  const Line& line = st.line;
  auto world = [&](mjtNum x, mjtNum y, mjtNum z, mjtNum out[3]) {
    for (int i = 0; i < 3; ++i) {
      out[i] = f.p0[i] + x * f.axis[i] + y * f.ey[i] + z * f.ez[i];
    }
  };

  // every point of the static line is pulled toward its neighbors with the
  // string's tension: the nut, the fingers and the fret crown on the nut side,
  // kinks under fingers on an open string, and the saddle; the ends of the
  // vibrating part are pulled toward their neighboring nodes
  mjtNum pts[kMaxFingers + 3][3], first[3], last[3];
  for (int j = 0; j < line.count; ++j) world(line.x[j], 0, line.z[j], pts[j]);
  mju_addToScl3(pts[line.count - 1], f.ez, w[n]);  // saddle on the bridge
  world(x0 + h, u[1], w[1] + line.At(x0 + h), first);
  world(f.length - h, u[n - 1], w[n - 1] + line.At(f.length - h), last);
  for (int j = 0; j < line.count; ++j) {
    mjtNum force[3] = {0, 0, 0};
    auto pull = [&](const mjtNum to[3]) {
      mjtNum dir[3];
      mju_sub3(dir, to, pts[j]);
      if (mju_normalize3(dir) > mjMINVAL) mju_addToScl3(force, dir, tension);
    };
    if (j == line.count - 1) {  // saddle
      pull(last);
    } else if (j == line.start) {  // where the vibrating part begins
      if (j > 0) pull(pts[j - 1]);
      pull(first);
    } else {  // nut side, or a kink under a finger
      if (j > 0) pull(pts[j - 1]);
      pull(pts[j + 1]);
    }
    if (j == line.count - 1 && !bridge_.empty()) {
      // the part along e_z drives the bridge joints
      const mjtNum fz = mju_dot3(force, f.ez);
      for (int k = 0; k < (int)bridge_.size(); ++k) {
        d->qfrc_passive[m->jnt_dofadr[bridge_[k]]] += config_.coupling[k] * fz;
      }
      mju_addToScl3(force, f.ez, -fz);
    }
    int body = line.geom[j] >= 0     ? m->geom_bodyid[line.geom[j]]
               : j == line.count - 1 ? m->site_bodyid[saddle_]
                                     : m->site_bodyid[nut_];
    mj_applyFT(m, d, force, zero, pts[j], body, d->qfrc_passive);
  }
  if (peg_ >= 0) {  // the string pulls the peg back toward unwinding
    d->qfrc_passive[m->jnt_dofadr[peg_]] -=
        tension * config_.post_radius / config_.gear;
  }
  if (pick_ >= 0) {
    mj_applyFT(m, d, state + kPickForce, zero, state + kPickPoint,
               m->geom_bodyid[pick_], d->qfrc_passive);
  }
}

void StringElement::ComputeSensor(const mjModel* m, mjData* d,
                                  int instance) const {
  const mjtNum* state = d->plugin_state + m->plugin_stateadr[instance];
  for (int i = 0; i < m->nsensor; ++i) {
    if (m->sensor_type[i] != mjSENS_PLUGIN || m->sensor_plugin[i] != instance)
      continue;
    mjtNum* out = d->sensordata + m->sensor_adr[i];
    Frame f;
    if (!GetFrame(m, d, &f)) {
      mju_zero(out, kNumSensorData);
      continue;
    }
    const mjtNum start = state[kStart];
    Statics st;
    GetStatics(m, d, f, state, &st);
    const mjtNum tension = Tension(st, state, f.length);
    const mjtNum speaking = f.length * (1 - start);
    if (tension <= 0) {  // slack: no pitch
      mju_zero(out, kNumSensorData);
      out[0] = speaking;
      continue;
    }
    const mjtNum b = mjPI * mjPI * config_.ei / (tension * speaking * speaking);

    // probe at a fixed distance from the saddle; 0 if it is on the nut side of
    // the fret
    const mjtNum x = (1 - config_.probe / (1 - start)) * N();
    mjtNum deflection = 0;
    if (x > 0) {
      const int j = std::min((int)x, N() - 1);
      const mjtNum a = x - j;
      deflection = (1 - a) * U(state)[j] + a * U(state)[j + 1];
    }
    // pull of the string on the saddle along e_z, toward its last node
    const int n = N();
    const mjtNum h = speaking / n, xl = f.length - h;
    const mjtNum dz = W(state)[n - 1] + st.line.At(xl) - W(state)[n];
    const mjtNum dy = U(state)[n - 1];
    out[0] = speaking;  // m
    out[1] = tension;   // N
    out[2] =
        std::sqrt(tension / st.mu) / (2 * speaking) * std::sqrt(1 + b);  // Hz
    out[3] = deflection;  // m, along e_y
    out[4] = tension * dz / std::sqrt(h * h + dy * dy + dz * dz);  // N
  }
}

void StringElement::Visualize(const mjModel* m, const mjData* d, mjvScene* scn,
                              int instance) const {
  const mjtNum* state = d->plugin_state + m->plugin_stateadr[instance];
  Frame f;
  if (!GetFrame(m, d, &f)) return;
  const int n = N();
  const mjtNum start = state[kStart];
  const mjtNum x0 = start * f.length, h = f.length * (1 - start) / n;
  const mjtNum* u = U(state);
  const mjtNum* w = W(state);
  auto add_capsule = [&](const mjtNum a[3], const mjtNum b[3]) {
    if (scn->ngeom >= scn->maxgeom) return;
    mjvGeom* g = scn->geoms + scn->ngeom++;
    mjv_initGeom(g, mjGEOM_CAPSULE, nullptr, nullptr, nullptr, config_.rgba);
    mjv_connector(g, mjGEOM_CAPSULE, config_.radius, a, b);
    g->category = mjCAT_DECOR;
    g->specular = 0.9f;
    g->shininess = 0.9f;
  };

  auto world = [&](mjtNum x, mjtNum y, mjtNum z, mjtNum out[3]) {
    for (int i = 0; i < 3; ++i) {
      out[i] = f.p0[i] + x * f.axis[i] + y * f.ey[i] + z * f.ez[i];
    }
  };

  // the static line on the nut side (at rest, under the fingers and onto the
  // crown), then the vibrating part riding on the static line
  Line line;
  StaticLine(m, d, f, start, &line);
  mjtNum prev[3], cur[3];
  world(line.x[0], 0, line.z[0], prev);
  for (int j = 1; j <= line.start; ++j) {
    world(line.x[j], 0, line.z[j], cur);
    add_capsule(prev, cur);
    mju_copy3(prev, cur);
  }
  for (int l = 1; l <= n; ++l) {
    const mjtNum x = x0 + l * h;
    world(x, u[l], w[l] + line.At(x), cur);
    add_capsule(prev, cur);
    mju_copy3(prev, cur);
  }

  // where the fret holds the string, when the string is not drawn pressed
  if (start > 0 && CrownDepth(start) <= 0 && scn->ngeom < scn->maxgeom) {
    mjtNum pos[3], size[3] = {(mjtNum)2.5 * config_.radius, 0, 0};
    mju_addScl3(pos, f.p0, f.axis, x0);
    const float dark[4] = {0.15f, 0.15f, 0.17f, 1.0f};
    mjvGeom* g = scn->geoms + scn->ngeom++;
    mjv_initGeom(g, mjGEOM_SPHERE, size, pos, nullptr, dark);
    g->category = mjCAT_DECOR;
  }
}

void StringElement::RegisterPlugin() {
  mjpPlugin plugin;
  mjp_defaultPlugin(&plugin);
  plugin.name = "mujoco.string";
  plugin.capabilityflags |= mjPLUGIN_PASSIVE | mjPLUGIN_SENSOR;
  plugin.nattribute = sizeof(kAttributes) / sizeof(kAttributes[0]);
  plugin.attributes = kAttributes;
  plugin.needstage = mjSTAGE_POS;
  plugin.nstate = StringElement::StateSize;
  plugin.nsensordata = +[](const mjModel* m, int instance, int sensor_id) {
    return kNumSensorData;
  };
  plugin.init = +[](const mjModel* m, mjData* d, int instance) {
    std::unique_ptr<StringElement> element = StringElement::Create(m, instance);
    if (!element) return -1;
    d->plugin_data[instance] = reinterpret_cast<uintptr_t>(element.release());
    return 0;
  };
  plugin.destroy = +[](mjData* d, int instance) {
    delete reinterpret_cast<StringElement*>(d->plugin_data[instance]);
    d->plugin_data[instance] = 0;
  };
  plugin.copy =
      +[](mjData* dest, const mjModel* m, const mjData* src, int instance) {
        const auto* from =
            reinterpret_cast<const StringElement*>(src->plugin_data[instance]);
        if (!from) return;
        if (auto* to =
                reinterpret_cast<StringElement*>(dest->plugin_data[instance])) {
          *to = *from;
        } else {
          dest->plugin_data[instance] =
              reinterpret_cast<uintptr_t>(new StringElement(*from));
        }
      };
  plugin.reset = +[](const mjModel* m, mjtNum* plugin_state, void* plugin_data,
                     int instance) {
    reinterpret_cast<StringElement*>(plugin_data)->Reset(plugin_state);
  };
  plugin.compute = +[](const mjModel* m, mjData* d, int instance,
                       int capability_bit) {
    auto* element = reinterpret_cast<StringElement*>(d->plugin_data[instance]);
    if (capability_bit & mjPLUGIN_PASSIVE)
      element->ComputePassive(m, d, instance);
    if (capability_bit & mjPLUGIN_SENSOR)
      element->ComputeSensor(m, d, instance);
  };
  plugin.advance = +[](const mjModel* m, mjData* d, int instance) {
    reinterpret_cast<StringElement*>(d->plugin_data[instance])
        ->Advance(m, d, instance);
  };
  plugin.visualize = +[](const mjModel* m, mjData* d, const mjvOption* opt,
                         mjvScene* scn, int instance) {
    reinterpret_cast<StringElement*>(d->plugin_data[instance])
        ->Visualize(m, d, scn, instance);
  };
  mjp_registerPlugin(&plugin);
}

}  // namespace mujoco::plugin::string_element
