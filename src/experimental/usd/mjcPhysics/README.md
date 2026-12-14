# mjcPhysics -- MuJoCo Physics Schemas for OpenUSD

This directory contains the USD schema definition of `mjcPhysics`. These
schemas allow for detailed specification of a MuJoCo simulation environment
directly within USD. The aim is not to replace UsdPhysics, but to extend
existing concepts and create new types only where is necessary.

The schemas are codeless: their plugin, the `generatedSchema.usda` and
`plugInfo.json` in this directory, needs no library. Their C++ classes are
header-only, in `include/mujoco/experimental/usd/mjcPhysics`, and their Python
classes in `mujoco.usd.MjcPhysics` are pure Python, so they also work outside
of MuJoCo in apps that support USD natively such as Omniverse, Houdini, and
Maya.

## Regenerating

After editing `schema.usda`, regenerate the plugin and the C++ and Python
classes with `usdexGenSchema`, from
[usd-exchange](https://pypi.org/project/usd-exchange/), in this directory:

```sh
uvx --from "usd-exchange[schema-dev]==3.1.0" usdexGenSchema schema.usda .
```

It writes `generatedSchema.usda` and `plugInfo.json` here, the C++ headers to
`include/mujoco/experimental/usd/mjcPhysics`, and the Python classes to
`python/mujoco/usd/MjcPhysics/_impl`. Then run `pre-commit` on the regenerated
files, which strips the trailing whitespace that the generator leaves in some
documentation comments.

For more detailed information please refer to
[our OpenUSD documentation](https://mujoco.readthedocs.io/en/latest/OpenUSD/index.html)
