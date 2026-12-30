## mdlcompiler (1.109.0 -> 1.109.1)

- Fix FBX morphs moving a vertex twice when the file has several points on one spot. Points that move alike become one vertex that moves once.
- Fix FBX points on one spot that move differently in a morph merging into one vertex, which made spikes.
