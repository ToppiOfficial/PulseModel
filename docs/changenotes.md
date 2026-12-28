## mdlcompiler (1.101.0 -> 1.105.0)

- `.mdlasm`: add Select faces mesh operation with ray-cast face picking and optional Select linked edge flood (format 36).
- `.mdlasm`: add Morph Params `generateStereoSplit` / `stereoSplitRatio` (default off / 0.9) and `FlexSplit::source` override flag (format 36).
- `.mdlasm`: add Merge Branches to Jigglebone Chain Optimize (default off): a chain that forks, or whose branches start at a root held still, becomes one chain and the mesh is skinned to it (format 36).
- `.mdlasm`: add Tip Axis to jigglebones (+X, +Y, +Z, -X, -Y, -Z, default +Z): the bone turns so the picked axis becomes +Z, after every realign of it (format 36).
