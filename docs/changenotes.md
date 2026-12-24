## mdldecompiler (0.23.5 -> 0.23.6)

- Bug fix: With `-newcommands`, a model with morphs on more than one mesh lost the shapes and rules the first mesh does not have, or failed to compile with "unknown controller". Every mesh the shapes need now gets its own `$datamodelflexes`.
