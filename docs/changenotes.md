## mdlcompiler (1.107.0 -> 1.109.0)

- `.mdlasm`: a Jigglebone Chain can be Multiple and start at several root bones, which swing together like the branches of one chain. Files without the type load as Single.
- `.mdlasm`: format 37. The bone collections PulseStudio keeps in the file are skipped. Needs PulseStudio 48.13.0; older files are converted when it opens and saves them.
- `.mdlasm`: Merge Branches in Jigglebone Chain Optimize merges the root bones of a Multiple chain that hang from the same bone.
