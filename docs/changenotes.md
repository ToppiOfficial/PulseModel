## mdlcompiler (1.99.0 -> 1.100.3)

- `.mdlasm`: a Twist trigger of a procedural bone can twist its helpers on another axis than its driver. Needs PulseStudio 45.35.0.
- `.mdlasm` files use format 35. Open and save older ones in PulseStudio before compiling.
- Faster compiles with the same output, most of all for models with LODs and for `.mdlasm` files with many Bone Markup skeleton edits.
- Removed the warnings about aim-at bones that may flick or point opposite their aim axis. They did not catch models that really have the problem.
- `.mdlasm`: warnings for input the compiler skips, ignores or changes, such as nodes with no bone, file or morph chosen, repeated nodes, names that are too long and animation nodes that are not connected.
- `.mdlasm`: a warning when a drawn vertex has no bone to take its weight, in any LOD.
- `.mdlasm`: a Compress with a frame skip below 1 is an error. The compile did not finish before.
- A warning when `$scale` is 0 or less.
