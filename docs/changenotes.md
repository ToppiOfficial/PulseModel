## mdlcompiler (1.88.0 -> 1.89.0)

- `$animblocksize` defaults to `lowres`, the animation storage every game reads. TF2, CS:S and HL2 cannot read the previous default. `highres` still writes the newer storage for L4D2, SFM and GMod.
- `$animblocksize` warns when neither `lowres` nor `highres` is given.
- `lowres` always stores the saved poses the way TF2 reads them, as `cachehighres` does.
- Bug fix: `<name>L` and `<name>R` were swapped for `flexpair`, `$morphsplitstereo` with a `splitfactor`, and the split factor in `.mdlasm`. If you swapped the names or used a negative factor to work around it, you have to swap back. Morphs split with painted balance were never affected.
- `flex ... split` moves one side of the face, as in studiomdl.
- `$skinnedLODs` is accepted and has no effect, since LOD meshes always keep their own weights.
