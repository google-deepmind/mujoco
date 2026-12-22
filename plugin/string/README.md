# String Plugin

A vibrating string, such as a guitar string, simulated inside `mj_step` as an
[engine plugin](https://mujoco.readthedocs.io/en/latest/programming/extension.html#engine-plugins).

- [Quick start](#quick-start)
- [Overview](#overview)
- [Example](#example)
- [Tuning and stretching](#tuning-and-stretching)
- [Body resonance](#body-resonance)
- [Attributes](#attributes)
- [Sensor](#sensor)
- [State](#state)
- [Numerics](#numerics)
- [Accuracy](#accuracy)
- [Performance](#performance)
- [Using it from Python](#using-it-from-python)
- [Benchmarks and training](#benchmarks-and-training)
- [Limitations](#limitations)

![A guitar whose tuners stretch its strings, next to a tuner reading](images/tuning.jpg)

*Tuning the A string. The pictures of the dark guitar show the physics of `acoustic.xml` with a more detailed look.*

## Quick start

**1. Build** MuJoCo with its plugins, and the Python package on top of it. From the repository root, on
Linux:

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DMUJOCO_BUILD_TESTS=OFF -DCMAKE_INSTALL_PREFIX="$PWD/install"
cmake --build build -j && cmake --install build
python3 -m venv venv && . venv/bin/activate
(cd python && bash make_sdist.sh)
MUJOCO_PATH="$PWD/install" MUJOCO_PLUGIN_PATH="$PWD/build/lib/mujoco_plugin" pip install python/dist/mujoco_core-*.tar.gz
```

**2. Pick a model** from [model/plugin/string](../../model/plugin/string):

| Model | What it is | Use it for |
|---|---|---|
| [string.xml](../../model/plugin/string/string.xml) | one string; fret, finger and pick sliders | learning the plugin |
| [guitar.xml](../../model/plugin/string/guitar.xml) | six strings and a pick on a rigid body | training: any timestep up to 2 ms |
| [acoustic.xml](../../model/plugin/string/acoustic.xml) | the same guitar with tuners and a body that resonates | sound and tuning: timestep up to 0.1 ms |

**3. Play it** in the viewer:

```bash
python -m mujoco.viewer --mjcf=model/plugin/string/acoustic.xml
```

![acoustic.xml: knobs on the headstock, six strings, a pick over the soundhole](images/viewer.jpg)

In the *Control* panel on the right, drag

- **strum** to sweep the pick across the strings,
- **E2 fret** ... **E4 fret** to fret them (0 is open),
- **E2 tuner** ... **E4 tuner** to turn their knobs (radians; 0 is in tune, positive is sharper).

The model runs at 1 % of real time so that you can see the strings move. Press `+` to speed it up. Pitch
and tension of each string are in the *Sensor* plot.

**4. Read it** from Python. Each string is a sensor with five numbers:

```python
import mujoco

model = mujoco.MjModel.from_xml_path("model/plugin/string/acoustic.xml")
data = mujoco.MjData(model)

data.actuator("A2 tuner").ctrl = 2.6  # turn the A string's knob by 150 degrees
while data.time < 0.3:
  mujoco.mj_step(model, data)

length, tension, pitch, deflection, force = data.sensor("A2").data
print(f"{pitch:.1f} Hz at {tension:.1f} N")  # 117.6 Hz at 152.9 N; it was 110.0 Hz at 133.9 N
```

## Overview

`mujoco.string` simulates the transverse vibration of a string stretched between two sites, the
*nut* and the *saddle*. The string is not built from bodies, joints or tendons: each instance
integrates its own partial differential equation, the stiff, lossy string with tension modulation,
in both transverse polarizations $u$ and $w$:

$$
\mu\,u_{tt} = T(t)\,u_{xx} - EI\,u_{xxxx} - 2\mu\sigma_0\,u_t + 2\mu\sigma_1\,u_{txx} + f,
\qquad
T(t) = T_0 + \frac{EA}{2L}\int_0^L \left(u_x^2 + w_x^2\right) dx .
$$

The string interacts with the rest of the model through:

- **anchors**: it pulls on the bodies of the nut and saddle sites with its tension, along the
  direction of its end segments (`mj_applyFT` into `qfrc_passive`). Moving the sites moves and
  stretches the string; with `pitch` set, the tension follows the nut-saddle distance.
- **frets**: a fret number, constant or read from an actuator's control, shortens the speaking
  length to $L\,2^{-n/12}$. The string between nut and fret is held at rest, as by a finger.
- **fingers**: sphere or capsule geoms that press the string toward the fretboard. A finger that
  pushes the string onto the crown of the next fret toward the saddle frets it there; the highest
  fret held wins. The string runs taut from the nut, under the fingers, over the crown, and pulls
  on the fingers' bodies with its tension, so a hand feels the string it frets. A finger that
  touches without fretting bends the open string.
- **a pick**: a sphere or capsule geom pushes the string by penalty contact, and the string pushes
  back on the pick's body at the contact point. A capsule pick that leans into the stroke releases
  the string when it slips off its tip, as a real pick does.
- **a tuner**: a hinge that winds the string onto a post. The string has an unstretched length; its
  tension is what it takes to stretch it along its path. See [Tuning](#tuning-and-stretching).
- **a bridge**: joints that stand for the modes of a soundboard. The string shakes them, and they move
  its end. See [Body resonance](#body-resonance).
- **a sensor** reporting speaking length, tension, frequency, deflection and the force on the bridge.

It renders itself as a chain of capsules (category decor).

## Example

```xml
<extension>
  <plugin plugin="mujoco.string">
    <instance name="A2">
      <config key="nut" value="nut"/>
      <config key="saddle" value="saddle"/>
      <config key="mu" value="6.588e-3"/>
      <config key="pitch" value="110"/>
      <config key="ei" value="3.3e-4"/>
      <config key="t60" value="5.5 1.1"/>
      <config key="pluck" value="0.2 0.003"/>
    </instance>
  </plugin>
</extension>

<worldbody>
  <site name="nut" pos="0 0 0"/>
  <site name="saddle" pos="0.648 0 0"/>
</worldbody>

<sensor>
  <plugin name="A2" instance="A2"/>
</sensor>
```

Example models: [string.xml](../../model/plugin/string/string.xml) (one string, with fret, finger and
pick sliders) and [guitar.xml](../../model/plugin/string/guitar.xml) (six strings in standard tuning, a
pick with strum, lift and tilt actuators) and [acoustic.xml](../../model/plugin/string/acoustic.xml) (the same
with tuners and a resonating body).

## Tuning and stretching

```mermaid
flowchart LR
  K["knob (hinge)"] -->|"1 / gear"| P["post"] -->|"winds up string"| E["strain e = path / l − 1"]
  F["finger or fret<br>lengthens the path"] --> E
  E --> T["tension EA (e − creep)"] --> H["pitch"]
  T -->|"torque −T r / gear"| K
```

By default a string has the tension that gives its `pitch` (or `tension`). Add a tuner, and its tension
follows from how far it is stretched:

```xml
<body name="tuner" pos="-0.05 0.05 0">
  <!-- the friction of the gears holds the knob; without it the string unwinds -->
  <joint name="A2 tuner" type="hinge" axis="0 1 0" damping="0.01" armature="1e-3"
         frictionloss="0.06" solimpfriction="0.9999 0.9999 0.001"/>
  <geom name="A2 knob" type="box" size="0.009 0.007 0.003" mass="0.005"/>
</body>
...
<!-- in the instance: ea is required, as it says how hard the string is to stretch -->
<config key="ea" value="25943"/>
<config key="peg" value="A2 tuner"/>
<config key="gear" value="14"/>
<config key="postradius" value="0.003"/>
<config key="afterlength" value="0.12"/>
...
<!-- optional: a motor that turns the knob to an angle -->
<position joint="A2 tuner" kp="50" dampratio="1" ctrlrange="-40 12" group="1"/>
```

The string is in tune at the joint's reference position. From there, as on a real guitar:

- **Turning the knob** changes the pitch. The A string of `acoustic.xml` goes up by a semitone in about
  135° of knob. Turned far enough down, the string goes slack: its tension and frequency read 0.
- **The knob feels the string**: the tension pulls it back with the torque $T r / \text{gear}$.
- **Fretted notes are a little sharp**, because pressing the string down to the fret stretches it: with
  0.5 mm of `action` at the first fret and 2.4 mm at the twelfth, by 1 to 4 cents.
- **New strings go flat**: with `creep="0.02 60"`, a string slowly gives up 2 % of its stretch, with a
  time constant of 60 s. It starts new at every reset. Tune it up again and it holds better.
- **Retuning while it rings** bends the note.

### Tuning it with a robot

The knobs of `acoustic.xml` can be turned in two ways:

| | How | Use it for |
|---|---|---|
| **Motors** (default) | set the control of `"A2 tuner"` to an angle | tuning from a script |
| **By hand** | switch the motors off, then grip a knob and turn it | robots |

The motors are actuator group 1, so one line hands the knobs over:

```python
model.opt.disableactuator = 1 << 1  # or in XML: <option actuatorgroupdisable="1"/>
```

Friction then holds each knob where it is left. The solid parts of the guitar and its knobs collide with geoms
of `contype` 1, the default, so a robot attached to the model needs no further setup. Turning a knob takes a
torque of 0.06 N m of friction, plus or minus up to 0.03 N m from the string. A parallel gripper does it with 3 N per
finger on the two flat faces.

To tune by ear, listen to the body, and match several harmonics at once rather than the fundamental alone. A
resonance close by pulls a single partial: the fundamental of the G string of `acoustic.xml`, next to the resonance
at 192 Hz, sounds 27 cents sharp while its harmonics are in tune.

## Body resonance

![The soundboard moves up while the air moves in, 60 times slower than real time](images/body.jpg)

*Soundboard (motion × 120) and air in the soundhole (× 8) of a strummed guitar. Orange is out, blue is in.*

A soundboard moves in a few shapes, its modes, each with a frequency and a damping. Model each one as a
mass on a slide joint, and name those joints in `bridge`:

```xml
<!-- a mode at frequency f: stiffness = m (2 pi f)^2, damping = m (2 pi f) / Q -->
<body name="top" pos="0.648 0 -0.008">
  <joint name="top" type="slide" axis="0 0 1" stiffness="90677" damping="3.3"/>
  <inertial pos="0 0 0" mass="0.075" diaginertia="1e-4 1e-4 1e-4"/>
</body>
...
<config key="bridge" value="top"/>
<config key="coupling" value="1"/>
```

Leave the saddle *site* on the fixed body of the guitar; `bridge` adds the motion of the modes to it.
`coupling` is how far the saddle moves up when the joint moves by 1: 1 where the string sits on the
crest of a mode, 0 on a node line, negative on the other side of it. The string's saddle then moves with
$\sum_k c_k q_k$, and the string pushes on each joint with $c_k F$. From this follows, with nothing else
to set:

- **The sound of the instrument**: the body amplifies the partials near its resonances.
- **Two-stage decay**: the vibration perpendicular to the soundboard drains into it, the one parallel to
  it rings on.
- **Sympathetic strings**: strings with the same `bridge` ring each other.
- **Wolf notes**: a string tuned onto a light, weakly damped mode splits or dies early.

`acoustic.xml` has three soundboard modes and the air in the box: a light piston in the soundhole, tied to
the soundboard by a tendon whose stiffness is that of the enclosed air, $\rho c^2 / V$. Together they
resonate at 106 and 192 Hz, as the air and top modes of a full-size acoustic guitar do.

To hear it, step at audio rate and differentiate the volume velocity of the body (area × velocity, summed
over the modes that move air):

```python
import mujoco
import numpy as np

RATE = 48000
model = mujoco.MjModel.from_xml_path("model/plugin/string/acoustic.xml")
model.opt.timestep = 1 / RATE
data = mujoco.MjData(model)


def play(seconds, strum):
  steps = round(seconds * RATE)
  start = data.actuator("strum").ctrl[0]
  flow = np.empty(steps)
  for i in range(steps):
    data.actuator("strum").ctrl = start + (strum - start) * (i + 1) / steps
    mujoco.mj_step(model, data)
    flow[i] = 0.035 * data.sensor("top").data[0] + 0.00608 * data.sensor("air").data[0]
  return np.diff(flow) * RATE  # proportional to the sound pressure in front of the guitar


data.actuator("lift").ctrl = 0.012  # pick over the strings, to the bass side, and down
play(0.1, strum=-0.035)
data.actuator("lift").ctrl = 0
play(0.1, strum=-0.035)
sound = np.concatenate([play(0.08, strum=0.035), play(3, strum=0.035)])
```

Write `sound / abs(sound).max()` to a WAV file to listen to it. The modes end at 410 Hz, so it is darker than a
real guitar; add some of the bridge force (sensor value 4) for the brightness of the higher modes.

## Attributes

| Attribute | Default | Meaning |
|---|---|---|
| `nut`, `saddle` | required | Site names of the two ends. The string runs from nut to saddle. Its transverse axes follow the nut site's frame: $w$ along the site's z axis (made orthogonal to the string), $u$ along $w \times$ string. |
| `mu` | required | Linear density, kg/m. |
| `tension` | | Static tension $T_0$, N. Exactly one of `tension` and `pitch`. |
| `pitch` | | Open-string fundamental, Hz: $T_0 = \mu (2 L f)^2$ with $L$ the current nut-saddle distance. |
| `segments` | 120 | Number of grid segments of the speaking length, 4 to 4096. |
| `ea` | 0 | Axial stiffness $EA$, N; enables tension modulation (pitch glide on hard plucks). |
| `ei` | 0 | Bending stiffness $EI$, N m²; makes the string inharmonic, $f_n = n f_0 \sqrt{1 + B n^2}$, $B = \pi^2 EI / (T L^2)$. |
| `t60` | `4 0.5` | Decay times (s, to −60 dB) of the open fundamental and of `fhigh`. Two numbers. |
| `fhigh` | 2000 | Frequency (Hz) of the second `t60` value. |
| `pluck` | | Initial triangular shape: `pos amp [angle]`: distance from the saddle as a fraction of the open string's length, amplitude (m) and polarization angle from $u$ toward $w$ (degrees). |
| `fret` | 0 | Constant fret number (0 = open, up to 24). Fractions are allowed, as with a slide. |
| `fretactuator` | | Actuator whose control is the fret number (give it zero gain and bias). Overrides `fret`. |
| `probe` | 0.2 | Where the deflection sensor reads: distance from the saddle as a fraction of the open string's length. |
| `pick` | | Sphere or capsule geom that plucks the string. Its body receives the reaction. |
| `fingers` | | Up to 16 sphere or capsule geoms (space-separated names) that fret the string by pressing it onto a fret. Their bodies receive the string's pull. |
| `action` | 0 | Height (m) of the open string above the fret crowns: one number, or two for fret 1 and fret 12 (linear along the string), as luthiers measure it. A finger frets once it pushes the string this far down at the crown. |
| `peg` | | Hinge joint of the tuner. Its angle, from the joint's reference, winds the string onto the post. Needs `ea`. |
| `gear` | 1 | Knob turns per post turn. |
| `postradius` | 0.003 | Radius of the post, m. |
| `afterlength` | 0 | Length of string beyond the nut and the saddle, m. It stretches along. |
| `creep` | | `fraction time`: the fraction (< 1) of its stretch that a new string gives up, and the time constant, s. Needs `ea`. |
| `bridge` | | Slide or hinge joints (up to 64, space-separated) that move the saddle along $w$. |
| `coupling` | all 1 | How far the saddle moves per unit of each `bridge` joint, one number per joint. |
| `minrate` | 0 | Minimum internal update rate, Hz. |
| `radius` | 0.0005 | Radius (m) for drawing and for pick contact. |
| `rgba` | `0.8 0.8 0.8 1` | Color. |

## Sensor

A plugin sensor on the instance has 5 values:

| Index | Value | Unit |
|---|---|---|
| 0 | speaking length (fret to saddle) | m |
| 1 | tension $T(t)$ | N |
| 2 | fundamental frequency $\frac{1}{2L_s}\sqrt{T/\mu}\,\sqrt{1+B}$ of the speaking length | Hz |
| 3 | deflection $u$ at `probe` | m |
| 4 | force on the saddle along $w$ (on the bridge), from the vibration | N |

The deflection at the probe is a pickup signal: sampled at an audio rate (for example
`timestep="2.0833e-5"`, 48 kHz) and summed over strings, it is the sound of the instrument.

## State

Each instance stores `10 + 4 (segments + 1)` numbers in `mjData.plugin_state`:

| Offset | Content |
|---|---|
| 0–2 | force of the string on the pick, world frame, N |
| 3–5 | point where that force acts, world frame, m |
| 6 | internal update rate, Hz |
| 7 | start of the speaking length, as a fraction of the nut-saddle distance |
| 8 | displacement of the saddle by the `bridge` joints, m |
| 9 | stretch given up by `creep`, as a strain |
| 10… | $u$, previous $u$, $w$, previous $w$ on the `segments + 1` grid nodes, m |

The whole string is therefore part of the simulation state: `mj_copyData`, `mj_resetData` and
rollouts are exact and deterministic, and a policy can observe the string shape directly.

## Numerics

- Explicit finite differences in space and time with simply supported ends.
- The plugin sub-steps internally at the largest step that is stable for the static tension and the
  stiffness (with a margin for pick contact), so any model `timestep` works and the pitch does not
  depend on it.
- The tension modulation is discretized so that it conserves energy at any amplitude (the extra
  tension of each sub-step solves one scalar linear equation), so a hard pluck does not make the
  string unstable.
- $\sigma_0$ and $\sigma_1$ are fitted to the two `t60` values with the dispersion relation of the
  stiff string, so the decay of each partial follows from the two numbers.
- The grid always spans the speaking length, so a fret is an exact boundary node; when the fret
  changes, the state is resampled with cubic interpolation and the string keeps ringing, minus the
  displacement at the new fret, where the finger brings it to rest. Neither this nor a change of
  the internal step adds energy.
- Pick contact is a penalty force between the pick (sphere, or the axis of a capsule) and each
  grid segment, with a stiffness tied to the node mass and internal step.
- Fingers and the fret crown set the string's static line: the taut polyline from the nut under
  the fingers to the crown (the lower convex hull of those points) and on to the saddle. The
  vibration rides on that line, so pressing a string does not excite it, and the anchors, crown
  and fingers each take the string tension along their two neighboring segments. A finger frets
  at the next fret toward the saddle when it pushes the string at least `action` times
  $(L - x)/(L - x_\text{fret})$ down, and releases it 2 % below that, so a finger at the threshold
  does not chatter.
- With a `bridge`, the saddle end of the grid is a moving boundary: it follows the joints, interpolated
  over the sub-steps, and the joints feel the string's force one step later. Together with a lossless
  soundboard mode at the string's own pitch, the total energy stays within 0.5 % over 4 s at 0.05 ms. The modes themselves are
  springs that MuJoCo integrates at the model timestep, so keep it at 0.1 ms or below.

## Accuracy

A2, 0.648 m, 120 segments, checked by `test/plugin/string/string_element_test.cc`:

| Check | Result |
|---|---|
| Open string vs Mersenne's law | −0.03 cents |
| Frets 1–24, each vs $f_0 2^{n/12}$ | within 0.03 cents |
| Bending stiffness ($B = 0.02$) vs $f_0\sqrt{1+B}$ | −0.06 cents |
| Model timestep 0.2, 1, 2 and 4 ms vs analytic | −0.02, −0.01, −0.01 and −0.01 cents |
| Decay of the fundamental over 1 s, `t60` 4 s | 15.002 dB (15 dB expected) |
| Energy of a lossless string after a 25 mm pluck, 2 s | conserved within 0.5 % |
| Anchor reaction at rest vs $T_0$ | exact |
| Finger fretting: speaking length and pitch at the next fret, the highest fret held winning | exact length, 0.01 cents |
| Pressing finger's reaction vs the statics of the bent string | exact (relative error 1e-14) |
| Tuner turned by −2 and 2.5 rad: simulated pitch vs the stretched string | within 1 cent |
| Relaxation of a new string (`creep`) after one time constant | within 0.2 % of the tension |
| String and lossless soundboard at the same pitch, 1 s | energy within 2 % |
| `mj_copyData`, `mj_resetData` | bitwise identical |
| All of the above in single precision (`mjUSESINGLE`) | pitch within 0.11 cents, sensors within 1 ulp |

## Performance

Intel i5-11300H laptop (4 cores), Release build, double precision. *× real time* is simulated
seconds per wall-clock second.

The cost depends on the internal rate, not on the model timestep. One string (A2, 120 segments):

| Model timestep | Time per step | Speed, one core |
|---|---|---|
| 1/48000 s (audio rate) | 2.6 µs | 8× real time |
| 0.1 ms | 3.1 µs | 32× |
| 1 ms | 12 µs | 83× |
| 2 ms | 22 µs | 92× |

`segments` trades accuracy for speed. The error of the fundamental and the number of partials
within 5 and 20 cents of the analytic string are for A2, sampled at 48 kHz; the speeds are for the
whole of `guitar.xml` with random frets and strums every 50 ms, stepped with `mujoco.rollout`:

| `segments` | Fundamental | Partials ≤ 5 / ≤ 20 cents | State per string | Guitar at 48 kHz, 1 core | Guitar at 2 ms, 1 core | Guitar at 2 ms, 4 cores |
|---|---|---|---|---|---|---|
| 30 | −0.8 cents | 2 / 5 | 1.0 kB | 2.8× real time | 32× | 85× |
| 60 | −0.2 cents | 5 / 10 | 2.0 kB | 2.2× | 12× | 37× |
| 120 (default) | −0.03 cents | 12 / 23 | 3.9 kB | 1.1× | 2.9× | 8.9× |
| 240 | −0.01 cents | 24 / 60 or more | 7.8 kB | 0.3× | 0.7× | 1.9× |

A string adds no degrees of freedom, bodies, contacts or constraints: `guitar.xml` has `nv` = 3, the
pick. The plugin is its own library, so models that do not use it are unaffected.

## Using it from Python

Python packages built with the plugin load it on `import mujoco`, and models that use
`mujoco.string` need no setup:

```python
import mujoco

model = mujoco.MjModel.from_xml_path("model/plugin/string/guitar.xml")
data = mujoco.MjData(model)
mujoco.mj_step(model, data)
length, tension, pitch, deflection, force = data.sensor("E2").data
```

With a package that does not bundle it, call `mujoco.mj_loadPluginLibrary` on the
`lib/mujoco_plugin/libstring_element.so` of a build of the same MuJoCo version first.

## Benchmarks and training

[guitar.xml](../../model/plugin/string/guitar.xml) is a playable instrument, and a starting point for
music benchmarks and for training robots to play:

| | What | Where |
|---|---|---|
| **Actions** | fret of each string, 0 (open) to 12 | actuators `E2 fret` … `E4 fret` |
| | pick: strum across the strings, lift, tilt | actuators `strum`, `lift`, `tilt` |
| | or a robot hand that frets by contact | name its fingertip geoms in `fingers` |
| **Observations** | speaking length, tension, pitch, deflection of each string | sensors `E2` … `E4` |
| | full string shape, force on the pick | `plugin_state`, see [State](#state) |
| **Rewards** | is the right note fretted? | sensor pitch against the target |
| | does it sound, in tune, on time? | the pickup signal, as below |

There are two ways to step it:

- **At audio rate**, `timestep` = 1/48000 s: the sum of the deflection sensors is the sound, one sample
  per step. Use this to score or record audio.
- **At control rate**, `timestep` = 1 to 2 ms: the same strings, up to 32 times faster than
  real time per core (30 segments). Pitch, tension and length read the same, but one deflection
  sample per step is too few to be audio. Use this to train on pitch, tension and contact.
  (At 4 ms the pick's actuators in `guitar.xml` are unstable; the strings are not.)

Run from the repository root, this strums an A major chord and scores what is heard, in about a
second:

```python
import mujoco
import numpy as np

STRINGS = ["E2", "A2", "D3", "G3", "B3", "E4"]
RATE = 48000  # one step per audio sample

spec = mujoco.MjSpec.from_file("model/plugin/string/guitar.xml")
spec.option.timestep = 1 / RATE
for plugin in spec.plugins:  # start silent; config is a copy, so assign it back
  plugin.config = {k: v for k, v in plugin.config.items() if k != "pluck"}
model = spec.compile()
data = mujoco.MjData(model)


def play(seconds, strum=None):
  """Steps the model, optionally sweeping the pick; returns the pickup signal."""
  steps = round(seconds * RATE)
  start = data.actuator("strum").ctrl[0]
  audio = np.empty(steps)
  for i in range(steps):
    if strum is not None:
      data.actuator("strum").ctrl = start + (strum - start) * (i + 1) / steps
    mujoco.mj_step(model, data)
    audio[i] = data.sensordata[3::5].sum()  # deflection of all six strings
  return audio


def cents_off(audio, target):
  """Pitch of the strongest peak within a semitone of the target, in cents from it."""
  spectrum = np.abs(np.fft.rfft(audio * np.hanning(len(audio)), 8 * len(audio)))
  freq = np.fft.rfftfreq(8 * len(audio), 1 / RATE)
  near = (freq > target * 2 ** (-1 / 12)) & (freq < target * 2 ** (1 / 12))
  return 1200 * np.log2(freq[near][spectrum[near].argmax()] / target)


# action: lift the pick over the strings and fret an A major chord ...
chord = {"E2": 0, "A2": 0, "D3": 2, "G3": 2, "B3": 2, "E4": 0}
data.actuator("lift").ctrl = 0.012
for name, fret in chord.items():
  data.actuator(f"{name} fret").ctrl = fret
play(0.1, strum=-0.035)

# ... then lower it and strum down at hand speed, 0.07 m in 80 ms
data.actuator("lift").ctrl = 0
play(0.1)
play(0.08, strum=0.035)
audio = play(1.0)

# observation: the sensors. reward: is every note of the chord heard, and in tune?
open_pitch = dict(zip(STRINGS, [82.41, 110.0, 146.83, 196.0, 246.94, 329.63]))
for name, fret in chord.items():
  length, tension, pitch, deflection, force = data.sensor(name).data
  target = open_pitch[name] * 2 ** (fret / 12)
  print(f"{name}: sensor {pitch:.1f} Hz, heard {cents_off(audio, target):+.1f} cents from {target:.1f} Hz")
```

It reads every string within 2 cents of its note. A hard strum stretches the strings, so they start
sharp and settle; two seconds later they are within 0.7 cents.

What to rely on, and what to watch for:

- **Deterministic**: copying `mjData`, `mj_getState`/`mj_setState` (`mjSTATE_FULLPHYSICS`, 23.7 kB for
  the guitar) and `mujoco.rollout` on any number of threads give bitwise identical results.
  Report `segments` and `timestep` with benchmark results, as they set the accuracy.
- **Robust**: random frets, strums, lifts and tilts every 50 ms, a harsher input than any player,
  run for 10 simulated minutes at 1 and 2 ms (2 minutes at 48 kHz) without a warning or a
  non-finite value.
- To send a state to another process, use `mj_getState`, not a pickled `MjData`.
- A finger does not mute a ringing string, so a benchmark cannot score damping yet; see
  [Limitations](#limitations) for what else is not modeled.

## Limitations

- Transverse vibration only: no longitudinal or torsional waves. The body resonates in the modes you
  give it, and only motion along $w$ couples to them.
- The string does not collide with geoms other than its pick and fingers. A finger on the
  vibrating part does not damp it (no muting), the fret crowns between a finger and the fret it
  holds do not lift the string, and without `peg` or `creep` pressing adds no tension.
- Plugins run on the CPU; MJX and MuJoCo Warp do not run this plugin.
