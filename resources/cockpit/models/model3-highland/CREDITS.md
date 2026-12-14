# 2024 Tesla Model 3 Highland

The cockpit mesh is adapted from the same GLB used to build the Bastille-Highland Isaac Sim scene.

- Artist credited in the source mesh: [RBLXSupercars](https://sketchfab.com/RBLXSupercars).
- Download-page uploader: [brandonleong28](https://sketchfab.com/3d-models/tesla-model-3-2024-36c52f3f89f6439c90310f14e8ff33f2).
- Original source recorded in the asset: [2024 Tesla Model 3](https://sketchfab.com/3d-models/2024-tesla-model-3-fd22be415215453693d67e33aa7812d0).
- Licence: [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).
- Public copy and previous modifications: [Tesla Studio Highland credits](https://github.com/aditano/tesla-studio/blob/0905e4274f197f47fbe22d562c8280bf3a420f40/public/models/highland/CREDITS.md).

OpenSurroundView converted the axes, centred the mesh and set its length to 4.72 m. The adaptation simplifies geometry, omits hidden interior details, partitions the rims and tires into four wheel groups, and uses silver-blue paint, tinted windows and one tire texture for the cockpit renderer. Tesla and its vehicle names are trademarks of Tesla, Inc.

To rebuild the cockpit GLB from the credited Tesla Studio asset, copy `tools/avm/prepare_highland.mjs` to a tool directory with `@gltf-transform/core@4.2.1`, `@gltf-transform/extensions@4.2.1` and `meshoptimizer@0.25.0` installed. Run `node prepare_highland.mjs /path/to/highland/model.glb /path/to/open-surround-view/resources/cockpit/models/model3-highland/model.glb`.
