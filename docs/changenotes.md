## mdlcompiler (1.89.7 -> 1.90.0)

- Bone scale animation. It is read from `scale` channels in DMX (vector or float) and from three extra numbers on an SMD skeleton line. Valve's own games do not read it; models without scale are unchanged.
- `$modelbudget bones` accepts at most 255 instead of 1024. A model with 256 bones no longer compiles, because the format cannot use the 256th bone like the others.
- `$texturegroup` accepts a base material that no mesh uses and keeps it in the skin table, like studiomdl. It gives a warning instead of an error.

## mdldecompiler (0.22.6 -> 0.23.0)

- Bone scale animation is written back to the DMX and SMD clips.
- A model part that is gone in a lower LOD is written as `removemodel` instead of a `replacemodel` to a mesh file that does not exist, so the script compiles.
- A model with eyelids on only one eye gets those eyelids on that eye, with their own heights, in the stock `.qc`. The line only works in mdlcompiler, because stock `dmxeyelid` needs two eyes.
