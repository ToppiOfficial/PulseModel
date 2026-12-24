## mdlcompiler (1.84.0 -> 1.86.0)

- `.mdlasm` procedural bones can use Smart Blend: every trigger becomes a target pose, and the bone compiles to up to 32 generated triggers fitted so the blend in game reaches those poses and moves evenly between them. Twist range sets how far the driver may twist without changing the pose. `.qc` output is unchanged.
- `.mdlasm` folders can sit in any category and inside any node, such as around the edits of a mesh. A folder that is off switches off everything in it. `.qc` output is unchanged.
- Reads `.mdlasm` format 32.
