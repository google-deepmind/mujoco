# Tendons

Examples of mechanisms built with
[spatial tendons](https://mujoco.readthedocs.io/en/latest/XMLreference.html#tendon-spatial).

<p float="left">
  <a href="https://live.mujoco.org/?model=github:google-deepmind/mujoco/main/model/tendon/idler_elbow.xml" title="Open in live.mujoco.org"><img src="https://www.gstatic.com/mujoco/model/tendon/idler_elbow.png" width="50%"></a>
</p>

Click the image to open the model in the browser viewer at [live.mujoco.org](https://live.mujoco.org).

| Model | Mechanism |
| --- | --- |
| [`idler_elbow.xml`](idler_elbow.xml) | A planar elbow driven by two antagonist tendons, each over an idler on the elbow axis and an idler on the forearm. |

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

* 20-11-2026: Initial release.
