# 2025 Xiaomi YU7

[2025 Xiaomi YU7](https://sketchfab.com/3d-models/2025-xiaomi-yu7-3b8daf98bbe54e1389e6bb107575105f) by [Ddiaz Design](https://sketchfab.com/ddiaz-design), [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). The creator credits the Xiaomi base model and GameModels Community. The [source GLB](https://github.com/jiaxiantao/3d-car-viewing/blob/faedd29de4fd5a746dafb623211d844d0434f10e/public/models/market/2025_xiaomi_yu7.glb) embeds the author, license and Sketchfab source. Its SHA-256 is `ed260f65c0a9df2ff606094dc6bfa4358d70eda914b143b355adda8bdcb11772`.

OpenSurroundView adapted the model for the noncommercial cockpit demo. Changes include baking the node transforms, fitting the body and wheel arches to the display profile, grouping four wheel assemblies, separating the brake calipers from the rotating discs and substituting cockpit finishes for the source materials. The front lens covers were removed to keep the projectors and running lights visible. This model uses the active vehicle profile for scale and wheel positions.

The adapted model is distributed under [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/). Keep this attribution, use the model only for noncommercial purposes and share adaptations under the same terms. The software and other assets retain their respective licenses. No endorsement is implied.

## Rebuild the model

Use the pinned [source GLB](https://raw.githubusercontent.com/jiaxiantao/3d-car-viewing/faedd29de4fd5a746dafb623211d844d0434f10e/public/models/market/2025_xiaomi_yu7.glb). Copy `tools/avm/prepare_yu7.mjs` and `tools/avm/cockpit_model.mjs` to a temporary tool directory containing `@gltf-transform/core@4.2.1`, `@gltf-transform/extensions@4.2.1` and `meshoptimizer@0.25.0`. Run from the repository root.

```sh
node /path/to/prepare_yu7.mjs /path/to/2025_xiaomi_yu7.glb resources/cockpit/models/xiaomi-yu7/model.glb
```

The converter checks the source SHA-256. The generated GLB is included for offline builds.
