## mdlcompiler (1.100.3 -> 1.101.0)

- `.mdlasm`: a Realign bone step can align a bone to its only child, and one in Skeleton or Bone Markup can leave animations as they are. Needs PulseStudio 46.9.0.
- `.mdlasm`: Skeleton Stack Operations also work in the Skeleton category. They replace the Realign Bone node.
- `.mdlasm`: a Realign bone step now also reaches bones that only a Bone Definition adds.
- `.mdlasm`: all unnamed Bone Markup Skeleton Stack Operations of a prefab are imported. Only the first one was before.
- `.mdlasm` files use format 36. Open and save older ones in PulseStudio before compiling.
