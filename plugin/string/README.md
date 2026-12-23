# String plugin

A vibrating string for musical instruments, implemented as an [engine
plugin](https://mujoco.readthedocs.io/en/latest/programming/extension.html#engine-plugins).

- [Example model](#example-model)
- [Playing the string](#playing-the-string)
- [Parameters](#parameters)
- [Sensor](#sensor)
- [Tuners](#tuners)
- [Body resonance](#body-resonance)
- [Implementation notes](#implementation-notes)
- [Accuracy and speed](#accuracy-and-speed)
- [Limitations](#limitations)

Implemented in [string_element.cc](string_element.cc). Example usage in [this folder](../../model/plugin/string/):

- [string.xml](../../model/plugin/string/string.xml): one string, with fret, finger and pick sliders.
- [guitar.xml](../../model/plugin/string/guitar.xml): six strings in standard tuning and a pick, on a rigid body. Runs
  at timesteps up to 2 ms.
- [acoustic.xml](../../model/plugin/string/acoustic.xml): the same guitar with tuners and a body that resonates. Runs at
  timesteps up to 0.1 ms.

![acoustic.xml: knobs on the headstock, six strings, a pick over the soundhole](images/viewer.jpg)

Each instance is one string between two sites, the *nut* and the *saddle*. It integrates the stiff, lossy string
equation with tension modulation in both transverse polarizations $u$ and $w$:

$$
\mu\,u_{tt} = T(t)\,u_{xx} - EI\,u_{xxxx} - 2\mu\sigma_0\,u_t + 2\mu\sigma_1\,u_{txx} + f,
\qquad
T(t) = T_0 + \frac{EA}{2L}\int_0^L \left(u_x^2 + w_x^2\right) dx .
$$

The string is not made of bodies, joints or tendons, and adds no degrees of freedom, contacts or constraints. Its shape
and velocity are part of `mjData.plugin_state`, so copies, resets and rollouts are exact.

## Example model

```xml
<mujoco>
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
</mujoco>
```

## Playing the string

The string interacts with the rest of the model through:

- **Anchors.** The string pulls on the bodies of the nut and saddle sites with its tension. Moving the sites stretches
  it.
- **Frets.** A fret number $n$, constant or read from an actuator's control, shortens the speaking length to
  $L\,2^{-n/12}$.
- **Fingers.** Sphere or capsule geoms that push the string down onto the crown of a fret stop it there. The highest
  fret held wins. The fingers feel the string's tension.
- **A pick.** A sphere or capsule geom pushes the string aside by penalty contact, and feels the reaction. A capsule
  that leans into the stroke releases the string when it slips off the tip.
- **A tuner.** A hinge joint that winds the string onto a post, see [Tuners](#tuners).
- **A bridge.** Joints that move the saddle and are shaken by the string, see [Body resonance](#body-resonance).

## Parameters

Required:

   - `nut`, `saddle`: names of the sites at the two ends. $w$ points along the z axis of the nut site, made orthogonal
     to the string, and $u$ along $w \times$ string.
   - `mu` [kg/m]: linear density.
   - `tension` [N] or `pitch` [Hz]: static tension, or the fundamental frequency it gives the open string. Exactly one.

String:

   - `segments`: number of grid segments of the speaking length, 4 to 4096 (default `120`).
   - `ea` [N]: axial stiffness $EA$. Enables tension modulation (default `0`).
   - `ei` [N m²]: bending stiffness $EI$. Makes the partials inharmonic, $f_n = n f_0 \sqrt{1 + B n^2}$ with $B = \pi^2
     EI / (T L^2)$ (default `0`).
   - `t60` [s]: decay times to −60 dB of the open fundamental and of the frequency `fhigh` (default `4 0.5`).
   - `fhigh` [Hz]: frequency of the second `t60` value (default `2000`).
   - `pluck` [-, m, deg]: initial triangular shape: distance from the saddle as a fraction of the length, amplitude, and
     optionally the angle from $u$ toward $w$ (default none).
   - `minrate` [Hz]: minimum rate of the internal steps (default `0`).
   - `probe`: where the sensor reads the deflection: distance from the saddle as a fraction of the length (default
     `0.2`).
   - `radius` [m]: radius for pick contact and rendering (default `0.0005`).
   - `rgba`: color (default `0.8 0.8 0.8 1`).

Frets, fingers and pick:

   - `fret`: constant fret number, 0 to 24. Fractions are allowed (default `0`, open).
   - `fretactuator`: actuator whose control is the fret number. Overrides `fret`. Give it zero gain and bias.
   - `fingers`: up to 16 sphere or capsule geoms that fret the string by contact.
   - `action` [m]: height of the open string above the fret crowns: one number, or two for frets 1 and 12 (default `0`).
   - `pick`: sphere or capsule geom that plucks the string.

Tuner:

   - `peg`: hinge joint of the knob. Requires `ea`.
   - `gear`: knob turns per turn of the post (default `1`).
   - `postradius` [m]: radius of the post (default `0.003`).
   - `afterlength` [m]: length of string beyond the nut and the saddle, which stretches along (default `0`).
   - `creep` [-, s]: fraction of its stretch, below 1, that a new string gives up, and the time constant. Requires `ea`
     (default none).

Bridge:

   - `bridge`: up to 64 slide or hinge joints that move the saddle along $w$.
   - `coupling`: how far the saddle moves per unit of each `bridge` joint, one number per joint (default all `1`).

## Sensor

A `plugin` sensor on the instance has 5 values:

| Index | Value | Unit |
|-------|-------|------|
| 0 | speaking length, from the fret to the saddle | m |
| 1 | tension | N |
| 2 | fundamental frequency of the speaking length | Hz |
| 3 | deflection $u$ at `probe` | m |
| 4 | force of the vibration on the saddle along $w$ | N |

At an audio-rate timestep, such as 1/48000 s, the deflection is the signal of a pickup. Summed over the strings, it is
the sound of the instrument.

## Tuners

![The knob winds the string onto its post, next to a tuner reading](images/tuning.jpg)

With `peg`, the tension follows from how far the string is stretched, instead of being constant. The string is in tune
at the joint's reference position. Turning the knob winds the string onto the post, `gear` times slower:

```xml
<body name="tuner" pos="-0.05 0.05 0">
  <!-- friction holds the knob; without it the string unwinds -->
  <joint name="A2 tuner" type="hinge" axis="0 1 0" damping="0.01" armature="1e-3"
         frictionloss="0.06" solimpfriction="0.9999 0.9999 0.001"/>
  <geom name="A2 knob" type="box" size="0.009 0.007 0.003" mass="0.005"/>
</body>
...
<config key="ea" value="25943"/>
<config key="peg" value="A2 tuner"/>
<config key="gear" value="14"/>
<config key="afterlength" value="0.12"/>
```

As on an instrument, the knob feels the tension, a fretted note is slightly sharp because pressing the string stretches
it, and a string that is let down far enough goes slack: its tension and frequency are then 0.

In `acoustic.xml` a position actuator turns each knob, for example `A2 tuner`, in radians: 135° raise the A string by a
semitone. These actuators are in group 1. Disable the group to let a robot turn the knobs, which friction then holds:

```xml
<option actuatorgroupdisable="1"/>
```

The knobs collide with geoms of the default `contype`. Turning one takes 0.03 to 0.09 N m, and 3 N per finger suffice to
grip it.

## Body resonance

![The soundboard moves up while the air moves in, 60 times slower than real time](images/body.jpg)

*Soundboard (motion × 120) and air in the soundhole (× 8) of a strummed guitar. Orange is out, blue is in.*

A mode of the soundboard is a mass on a slide joint, with `stiffness` $m(2\pi f)^2$ and `damping` $2\pi f m / Q$:

```xml
<body name="top" pos="0.648 0 -0.008">
  <joint name="top" type="slide" axis="0 0 1" stiffness="90677" damping="3.3"/>
  <inertial pos="0 0 0" mass="0.075" diaginertia="1e-4 1e-4 1e-4"/>
</body>
...
<config key="bridge" value="top"/>
```

The saddle site stays on the fixed body, and the plugin adds $\sum_k c_k q_k$ to its position, where $c$ is `coupling`.
The string pushes on each joint with $c_k F$. Strings that share a `bridge` make each other ring. The modes are ordinary
joints that MuJoCo integrates at the model timestep, which should be 0.1 ms or less.

In `acoustic.xml` three modes of the soundboard and the air in the box, a piston in the soundhole coupled by a tendon,
resonate at 106 and 192 Hz. The volume velocity of the body is the area-weighted sum of the joint velocities; its time
derivative is proportional to the sound pressure in front of the guitar:

```python
flow = 0.035 * data.sensor("top").data[0] + 0.00608 * data.sensor("air").data[0]
```

## Implementation notes

- Space and time are discretized by explicit finite differences. The plugin takes internal steps at the largest stable
  size, so pitch does not depend on the model timestep.
- Tension modulation conserves energy at any amplitude. Each internal step solves one scalar linear equation for it.
- $\sigma_0$ and $\sigma_1$ are computed from `t60` with the dispersion relation of the stiff string.
- The grid spans the speaking length, so a fret is exactly on a node. When the fret changes, the state is resampled by
  cubic interpolation, which does not add energy.
- Fingers and the fret crown define the static line of the string, on which the vibration rides, so pressing a string
  does not excite it.
- An instance has `10 + 4 (segments + 1)` state variables:

| Offset | Content |
|--------|---------|
| 0–2 | force of the string on the pick, world frame, N |
| 3–5 | point where that force acts, world frame, m |
| 6 | internal update rate, Hz |
| 7 | start of the speaking length, as a fraction of the nut-saddle distance |
| 8 | displacement of the saddle by the `bridge` joints, m |
| 9 | stretch given up by `creep`, as a strain |
| 10… | $u$, previous $u$, $w$, previous $w$ at the grid nodes, m |

## Accuracy and speed

Checked by [string_element_test.cc](../../test/plugin/string/string_element_test.cc) for an A string (110 Hz, 0.648 m)
with 120 segments, in double precision:

| Check | Result |
|-------|--------|
| Pitch, open and at frets 1–24, against $f_0 2^{n/12}$ | within 0.04 cents |
| Pitch at timesteps of 0.2, 1, 2 and 4 ms | within 0.02 cents |
| Pitch with bending stiffness, $B = 0.02$ | within 0.06 cents |
| Pitch after turning a tuner by −2 and 2.5 rad | within 1 cent |
| Decay over 1 s, 15 dB expected | 15.002 dB |
| Energy of a lossless string after a 25 mm pluck, 2 s | within 0.5 % |
| Energy of a string and a lossless soundboard mode at its pitch, 1 s | within 2 % |

Simulated seconds per second on a 4-core i5-11300H laptop, in double precision. `guitar.xml` is stepped by
`mujoco.rollout` with random frets and strums every 50 ms. The cost depends mostly on the internal steps, about 32 kHz for
this A string, and only a little on the timestep:

| Model | `segments` | Pitch error | Partials within 5 cents | 1/48000 s | 2 ms | 2 ms, 4 cores |
|-------|------------|-------------|-------------------------|-----------|------|---------------|
| one A string | 120 | −0.03 cents | 12 | 10× | 88× | |
| `guitar.xml` | 30 | −0.8 cents | 2 | 2.4× | 32× | 93× |
| | 60 | −0.2 cents | 5 | 1.9× | 12× | 39× |
| | 120 | −0.03 cents | 12 | 1.1× | 2.9× | 9.5× |
| | 240 | −0.01 cents | 24 | 0.4× | 0.6× | 1.9× |

`acoustic.xml` runs at 2.2× real time at its timestep of 0.1 ms. These speeds need a build with optimization and AVX, the
default of MuJoCo's CMake configuration.

## Limitations

- Transverse vibration only: no longitudinal or torsional waves.
- The string collides only with its pick and fingers. A finger does not mute the part of the string that rings.
- The shape of a slack string is not simulated.
- Not supported by MJX and MuJoCo Warp.
