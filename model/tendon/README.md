# Tendons

Examples of mechanisms built with
[spatial tendons](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-spatial).

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/winch.xml" title="Open in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/winch.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/idler_elbow.xml" title="Open in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/idler_elbow.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/capstan_wrap.xml" title="Open capstan_wrap.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/capstan_wrap.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/capstan_turns.xml" title="Open capstan_turns.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/capstan_turns.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/capstan_drum.xml" title="Open capstan_drum.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/capstan_drum.png" width="32%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/capstan_sites.xml" title="Open capstan_sites.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/capstan_sites.png" width="32%"></a>
</p>
<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/capstan_scales.xml" title="Open capstan_scales.xml in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/capstan_scales.png" width="32%"></a>
</p>

Click the image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

| Model | Mechanism |
| --- | --- |
| [`winch.xml`](winch.xml) | A motor-driven drum reels in a hanging load over an idler sheave. |
| [`idler_elbow.xml`](idler_elbow.xml) | A planar elbow driven by two antagonist tendons, each over an idler on the elbow axis and an idler on the forearm. |
| [`capstan_wrap.xml`](capstan_wrap.xml) | A counterweight holds a load three times heavier over a fixed post, until an idler arm reduces the wrap angle below the capstan limit. |
| [`capstan_turns.xml`](capstan_turns.xml) | Four posts wrapped with ½ to 3½ turns hold the same load; the fewer the turns, the sooner the rope slips. |
| [`capstan_drum.xml`](capstan_drum.xml) | A motor-driven drum pressed into a rope between two spring scales, which show the tension on either side. |
| [`capstan_sites.xml`](capstan_sites.xml) | A crank tugs a rope through six frictional eyelets; the weights hanging between them move less the further they are from the crank. |
| [`capstan_scales.xml`](capstan_scales.xml) | Two spring scales joined by a rope over a fixed post; which one reads higher depends on which way the rope last slipped. |

## Winch

An example of a [spatial tendon](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-spatial) that
winds around a drum. A geom in a tendon path normally wraps the tendon along the shortest path, which covers less than
one turn. With the [turns](https://mujoco.readthedocs.io/en/latest/XMLreference.html#spatial-geom-turns) attribute
the geom is a [spool](https://mujoco.readthedocs.io/en/latest/modeling.html#cspool): the tendon is anchored to the
drum and winds around it by any number of turns, which follows from the angle of the hinge that the drum turns on.

**Path.** The rope starts at the site `rope_end` on the drum, winds around the drum, leaves it along the common tangent
to the sheave, wraps over the sheave and ends at the hook of the load. The drum and the sheave form a
[wrapping chain](https://mujoco.readthedocs.io/en/latest/modeling.html#cwrapchain): the side site `sheave_top` selects
the side of the sheave that the rope passes, and the turns are counted around the center of the sheave. The anchor is
displaced from the plane of the sheave along the axis of the drum, so the turns form a helix, whose pitch changes as
the rope pays out. With the anchor in the plane of the sheave, perpendicular to the axis, all turns would lie on one
circle.

**Sign convention.** The value of `turns` is positive if the rope, followed from the sheave to its anchor, turns
around the hinge axis in the positive direction. Positive turns are those which positive rotation of the hinge winds
on. Here the rope runs over the top of the drum towards the mast, so the hinge axis points along `-y`: positive drum
angles wind the rope in and lift the load, and the tension of the rope drives the drum in the negative direction.

**Forces.** The rope is a [limited](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-spatial-limited)
tendon: its length limit is a one-sided constraint, so it holds the load but goes slack when pushed. Its tension pulls
on the drum at the point where the rope leaves it, so the hinge of the drum carries the weight of the load, and the
motor carries the tension times the radius of the drum.

**Limits.** The drum holds about one turn in the initial configuration. If more than that is paid out, the rope goes
straight from its anchor to the sheave and then winds around the drum the other way. The control range of the motor
covers both directions.

## Idler elbow

An example of a [wrapping chain](https://mujoco.readthedocs.io/en/latest/modeling.html#cwrapchain): consecutive cylinder
geoms in the path of a spatial tendon, with no sites between them. The cylinders have parallel axes and each has a
[side site](https://mujoco.readthedocs.io/en/latest/XMLreference.html#spatial-geom-sidesite), which selects the side of
the cylinder that the tendon passes. The tendon is the shortest path that passes each cylinder on its side, and it lifts
off a cylinder when the taut path no longer touches it.

**Path.** Each tendon starts at an origin site on the fixed upper arm, passes the idler on the elbow axis and the idler
on the forearm, and ends at an insertion site near the tip of the forearm. The flexor (orange) passes both idlers on
one side, the extensor (blue) on the other.

**Lift-off.** As the elbow flexes, the flexor lifts off the idler on the elbow axis at about 7°, and then off the idler
on the forearm at about 57°, after which it runs straight from origin to insertion. The extensor does the same for
negative angles. The picture shows the keyframe `one_lifted`. Tendon length and moment arm are continuous through each
lift-off and touchdown.

**Limits.** A side site also determines how the tendon passes the neighboring cylinders of the wrapping chain. When the
projection of a side site onto its idler swings behind the neighboring idler, the tendon jumps to the other side of that
neighbor. Here this happens beyond 100° of the elbow, and the range of the elbow, ±80°, keeps a margin from it.

## Capstan friction

Five examples of [capstan friction](https://mujoco.readthedocs.io/en/latest/modeling.html#ccapstan), set with the
`capstan` attribute of a wrapped [geom](https://mujoco.readthedocs.io/en/latest/XMLreference.html#spatial-geom-capstan)
or of a [site](https://mujoco.readthedocs.io/en/latest/XMLreference.html#spatial-site-capstan). The ropes have the
default color, so the visualizer colors them by tension: orange where it is above the reference tension, blue
where it is below. See also [MuJoCable](https://github.com/MuJoCable/mujoco-cable-dynamics)
([Zhang et al., 2026](https://arxiv.org/abs/2609.09612)), which inspired MuJoCo's capstan friction and supports
iterative cable routing over general and mesh surfaces.

**Wrap angle.** In `capstan_wrap.xml` a 1 kg counterweight holds a 3 kg load over a fixed post. The `wrap` slider
swings an idler arm, which changes the angle of the rope around the post. The load hangs still while the angle is
above ln(3)/μ = 114°, and slides when it is below. Swinging the arm back catches the load.

**Turns.** In `capstan_turns.xml` four identical posts each carry a 6 kg load against a 1 kg counterweight, with ½, 1½,
2½ and 3½ turns of rope. The holding ratio grows exponentially with the angle, here by a factor of about 2 per turn.
From rest the first two loads drop, the third is just past its limit and slides slowly, and the fourth holds. The
`extra_load` slider adds or removes weight on all four loads, and they let go in order of wrap. A wrapped geom covers
less than one turn, so each post is wrapped several times in a row, through guide sites just off its surface.

**Driven drum.** In `capstan_drum.xml` a rope runs between two spring scales over two smooth rollers. The `press`
slider pushes a drum into the rope, which sets the wrap angle, and the `spin` slider applies a torque to the drum.
With the drum lifted clear both scales read 20 N. Pressed in, the drum holds the rope up to the capstan limit, and
the scales differ by the torque divided by the drum radius, 10 N per N·m. Beyond the limit the rope slips and the
scales settle at the capstan ratio, 20 N and 80 N at full depth.

**Sites.** In `capstan_sites.xml` a crank tugs a rope back and forth through six fixed eyelets, with a weight
hanging on the rope between each pair. Each eyelet is a frictional site, and passes on only the part of a change
in tension that exceeds its capstan limit. The weight next to the crank rises and falls by 135 mm, the fifth by
14 mm. The `speed` slider sets the speed of the crank, which already turns when the model loads.

**Spring scales.** In `capstan_scales.xml` two spring scales are joined by a rope that makes half a turn over a
fixed post. The `pull` slider draws the right scale down. At first only its own spring stretches, because the post
holds the rope; once its tension reaches e^(μπ) ≈ 3 times that of the left scale the rope slips and both rise
together. Moving the slider back reverses the roles, so the same slider position can leave either scale reading
higher, depending on which way the rope last slipped.

## Changelog

* 06-12-2026: Added the capstan friction examples.
* 21-11-2026: Added the winch.
* 20-11-2026: Initial release.
