# Taycan Turbo S cockpit adaptation

The original model is [Porshe Taycan](https://sketchfab.com/3d-models/porshe-taycan-c6004141452e4d3ab048bf0fee52666d) by [Mikhail Hamanovich](https://sketchfab.com/mihailhamanovich), licensed under [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).

The [WarehouseDT conversion by Aayush-kmr](https://github.com/Aayush-kmr/WarehouseDT/tree/489abe982846b8781e03d4a0394adc38a2c56ad9/twin/cars) simplified the pre-facelift body, separated wheel groups, prepared materials and lamp groups, removed the rear plate and compressed the mesh. The converted file carries the original attribution and CC BY 4.0 license.

OpenSurroundView adapted that mesh for a Turbo S appearance. Changes include decoding and centering the geometry, separating the four-point running lights, distinguishing the rim and brake surfaces, fitting yellow calipers to the wheel groups, matching the wheel arches to the default profile, closing gaps behind the B-pillars, removing badge decals and preparing selectable paint and tinted glass. This display asset uses the active vehicle profile for scale and wheel positions. It is not a factory CAD or calibration reference. The adapted model is provided under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Brand names and trademarks belong to their respective owners. No endorsement is implied.

## Rebuild the model

Download the [source GLB](https://raw.githubusercontent.com/Aayush-kmr/WarehouseDT/489abe982846b8781e03d4a0394adc38a2c56ad9/twin/cars/porsche_taycan.glb). Copy `tools/avm/prepare_taycan.mjs` and `tools/avm/cockpit_model.mjs` to a temporary tool directory containing `@gltf-transform/core@4.2.1`, `@gltf-transform/extensions@4.2.1` and `meshoptimizer@0.25.0`. Run from the repository root.

```sh
node /path/to/prepare_taycan.mjs /path/to/porsche_taycan.glb resources/cockpit/models/taycan-turbo-s/model.glb
```

The converter checks the source SHA-256. The generated GLB is included for offline builds.
