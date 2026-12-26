## mdlcompiler (1.92.1 -> 1.99.0)

- New `.mdlasm` node: Jigglebone Chain. It turns a bone and every bone below it, branches included, into jigglebones that swing as one soft chain, with Pull, Spring, Stiffness and Gravity as on a soft bone in Unity. Needs PulseStudio 45.30.0.
- Jigglebone Chain: a heavy region with its own reach to either side, and angle, yaw and pitch limits for the whole chain. A curve sets how much of yaw and pitch holds along it.
- Jigglebone Chain: Align Chain turns its bones in the rest pose, so their Z axis points down the chain and they share one roll.
- Jigglebone Chain works inside Jigglebone Chain Optimize, which compiles each branch of it with Output Bones bones.
- `.mdlasm` files use format 34. Open and save older ones in PulseStudio before compiling.
