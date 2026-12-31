Importing
=========

.. WARNING:: OpenUSD support is currently experimental and subject to frequent change.

MuJoCo can load assets from OpenUSD files (``.usd``, ``.usda``, ``.usdc``, ``.usdz``). This allows you to incorporate
assets and scenes defined in USD into your MuJoCo simulations.

USD in MJCF
-----------------------------

If you have installed ``mujoco-usd`` in Python (``pip install mujoco-usd`` or ``pip install mujoco[usd]``, which
automatically registers the ``usd_decoder`` plugin when ``mujoco`` is imported) or have :doc:`built MuJoCo with USD
enabled <building>`, you can reference USD assets from MJCF via the ``<model`` tag with content type ``text/usd``.

.. code-block:: xml
    :caption: example.xml

    <mujoco>
      <asset>
        <model file="chair.usdz" name="chair" content_type="text/usd"/>
      </asset>

      <worldbody>
        <attach model="chair" prefix="chair_"/>
      </worldbody>
    </mujoco>

In this example the ``<model file="chair.usdz"/>`` line in ``<asset>`` tells MuJoCo to load and process the USD file.
As with any other :ref:`model asset<asset-model>`, this does not add anything to the scene by itself: the
:ref:`attach<body-attach>` element inserts the contents of the USD file into the kinematic tree. Without it, the
compiled model contains only the world body.

