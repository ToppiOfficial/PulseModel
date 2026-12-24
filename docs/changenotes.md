## mdlcompiler (1.90.0 -> 1.92.0)

- `.mdlasm` format 33. Older files are converted by opening and saving them in PulseStudio.
- A Sequence's clip settings, weight list and IK rules apply to every clip linked straight to its Blend. Clips with their own commands got only the frame rate before.
- A Walk Frame node can extract motion for the rest of the clip, with a rollback. It replaces the Motion settings of Animation and Sequence nodes.
- A Walk Frame node added in PulseStudio extracts motion. It measured the travel at frame 0 before, so nothing moved.
- Transition nodes, linked to the entry and exit of a Sequence.
- The Reference, Compare and Center of a Blend can be linked to an Animation, which then compiles even when nothing else uses it.
- Animations made from the same clip are no longer merged as duplicates when only a value of `derivative`, `compress`, `lineardelta` / `splinedelta`, `noanimation` / `noanim_keepduration`, `counterrotate` or `forceboneposrot` differs. The second one was dropped and its sequence played the first.
- Bug fix: The hull of a `$collisionmodel`, or of a `$physicsmodel` with one body, was turned 90 degrees from the model and ignored `$origin` when it came from a mesh file. `$staticprop`, `$collisionjoints` and generated hulls were not affected. A script from an older mdldecompiler has the hull turned already, so decompile the model again.
- Bug fix: `$jointconstrain` friction was five times too strong. It is stored as a fifth of the written value, like studiomdl. `$physicsjoint` is unchanged.
- Bug fix: `X`, `Y`, `Z`, `XR`, `YR` and `ZR` on their own in an animation hold the root bone in place on that axis.
- Bug fix: `ikfixup` turned the foot with the leg. The foot keeps the rotation it has in the clip.
- Bug fix: Animations that differ only in the step count of `ikrule autosteps` are no longer merged.
- Bug fix: `$bonecullmethod none` took the bind pose from an animation written before `$body`.
- `$rootbone` in `$collisionjoints` moves the collision of that bone to the topmost bone above it, like studiomdl.
- Sequence and animation options are accepted after the closing `}` on the same line.
- `$jointconstrain` accepts `free`, `fixed` and `limit` without numbers.
- `flexfile`, `vcafile`, `eyelid`, `$vta` and `$vca` accept a file name without its extension.
- `$motionrollback 0` is accepted.
- An IK rule that needs a frame past the end of an animation that does not loop gives an error instead of a crash.

## mdldecompiler (0.23.0 -> 0.23.1)

- Bug fix: The collision mesh of a model with one body is written in the pose of the model's mesh, so the script compiles right in mdlcompiler and studiomdl.
- Bug fix: `$jointconstrain` friction is written as the value a script needs, five times the stored one.
