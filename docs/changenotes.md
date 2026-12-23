## mdlcompiler (1.82.1 -> 1.84.0)

- `.mdlasm` Replace Material merges a material into the one it is replaced with when the model already has it, so both draw as one material and mesh. `.qc` output is unchanged.
- Fixed eyeballs attached to the wrong bone when a Skeleton band edit or Jigglebone Chain Optimize in a `.mdlasm` removes bones. `.qc` output is unchanged.
- `.mdlasm` Jigglebone Chain Optimize follows the full chain more closely: its jigglebones are fitted to simulated running, turning, leaning and jumping, limits and springs are shared evenly along the chain, and weights blend smoothly between the bones it keeps. `.qc` output is unchanged.
- Fixed a hitbox shifting with its bone when Jigglebone Chain Optimize in a `.mdlasm` moves that bone. `.qc` output is unchanged.
- `.mdlasm` Flex Graph rules can read morphs and local vars with any name, such as Japanese or Chinese ones.
- `.qc` flex rules and `$renamemorph` read morph, local var and controller names with non-ASCII characters, such as `%ウインク2`. Rules with plain English names compile as before.

## mdldecompiler (0.22.2 -> 0.22.3)

- Keeps non-ASCII bone, morph, mesh, animation, hitbox and weight list names stored as UTF-8 instead of renaming them. A morph used by a rule is still renamed to flex<index> when rule text cannot spell it, such as a non-ASCII name with a space.
- Notes in a stock `.qc` when its flex rules use names stock studiomdl cannot read.

## Subtools

- l4d_animswap (0.3.2): Keeps non-ASCII bone names stored as UTF-8 instead of renaming them.
- vmd2valvebiped (2.4.2): Keeps non-ASCII bone names stored as UTF-8 instead of renaming them.
