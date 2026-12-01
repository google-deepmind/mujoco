# Tendons

Examples of mechanisms built with
[spatial tendons](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-spatial).

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/winch.xml" title="Open in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/winch.png" width="45%"></a>
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/idler_elbow.xml" title="Open in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/idler_elbow.png" width="45%"></a>
</p>

Click the image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

| Model | Mechanism |
| --- | --- |
| [`winch.xml`](winch.xml) | A motor-driven drum reels in a hanging load over an idler sheave. |
| [`idler_elbow.xml`](idler_elbow.xml) | A planar elbow driven by two antagonist tendons, each over an idler on the elbow axis and an idler on the forearm. |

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

## Changelog

* 21-11-2026: Added the winch.
* 20-11-2026: Initial release.
