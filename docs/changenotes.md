## mdlcompiler (1.105.0 -> 1.107.0)

- `.mdlasm`: add Clone Morph (format 36): copies a morph under a new name before `$setflex`, wrinkle scales and stereo splits, so the copy is whole and takes its own split. A missing or empty source morph is skipped with a warning, and an unused copy is culled like any other morph.
- `.mdlasm`: add Import Origin and Import Angles to meshes (format 36): moves and rotates the imported file, its skeleton and its morphs, after Import Scale and before `$scale`.
- Fix FBX files whose nodes share a name: nodes at different places merged into one bone, which moved their meshes out of place. The first keeps the name and the others are numbered (`wheel`, `wheel_2`). Nodes at the same place stay one bone.
- `.mdlasm`: a procedural bone that compiles to more than 32 triggers (a Trigger Twist counts as 3) keeps them all and warns, because Source SDK 2013 holds 32 per bone and can crash above that. Smart Blend still reads the first 32.
- `.qc`, `.vrd` and joints DMX still drop the triggers past 32, now with one proper warning per bone.
- Fix `.vrd` helpers with more than 32 triggers and a `<rotateaxis>` or `<jointorient>`: every dropped trigger rotated the pose of the 32nd one again.
