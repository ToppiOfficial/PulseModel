## mdlcompiler (1.113.0 -> 1.114.1)

- `.mdlasm`: Smart Blend gives each trigger its own tolerance. Procedural bones move more evenly between the poses, stay closer to the wanted motion when the driver twists, and hold their pose further past the last trigger. `.qc` is unchanged.
- `.mdlasm`: reads the Bake to rig step of a Skeleton Edit. It rigs the vertices of selected bones, such as the chains of a coat, to the body bones they cover, removes them, and fits the bones left at the chain ends to the result. `.qc` is unchanged.
- Bug fix: A `$collisionjoints` piece sat turned on its bone when `$ikchain`, `$realignbones` or the fixup values of `$definebone` turn that bone. Bones that already point at their child were not affected.
- Bug fix: `ikfixup` bent the knee in the wrong direction. The leg now bends like in studiomdl.
- Bug fix: `$lockbonelengths` turned the end bone of an `$ikchain` along with the leg.
