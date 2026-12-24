## mdlcompiler (1.86.0 -> 1.88.0)

- `studio` lines in `$bodygroup` accept `reverse` and `scale`, the same as `$body`. `faces`, `bias` and `subd` are accepted and ignored on both.
- `replacemodel` in `$lod` accepts `reverse`.
- `$attachment` accepts `x_and_z_axes`, a rotation given as an X and a Z axis.
- `$hbox` accepts a quoted name right after the box size.
- `$maxconvexpieces` accepts numbers above 40, and `$rollingDrag` is accepted and ignored like in studiomdl.
- A `$collisionmodel` with more pieces than `$maxconvexpieces` keeps them all and warns, instead of becoming one hull.
- `$collapsebones` is accepted and has no effect, so stock QCs that use it compile. Bone collapse is already on by default, and `$bonecullmethod` still controls it.
- Models with LODs write fewer vertices: a lower LOD reuses a matching vertex even when its tangent direction differs slightly. The `.vvd` is smaller, and so is the `.mdl` of models with flexes.
- A sequence's `keyvalues` are written inside an `mdlkeyvalue` block, the same as studiomdl. Text that already starts with `mdlkeyvalue` is kept as it is.
- The `.mdl` header stores the physics mass, the same total as in the `.phy`.

## mdldecompiler (0.22.3 -> 0.22.4)

- A sequence's `keyvalues` are written without the outer `mdlkeyvalue` block, so studiomdl no longer nests it twice.
