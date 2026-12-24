## mdldecompiler (0.23.1 -> 0.23.5)

- Bug fix: A sequence that blends several animations kept its weight list only on the first one. Compiled again, its pose layers took over bones they should leave alone, which could turn the whole model. Every `$animation` now has its own `weightlist`.
- Bug fix: A decompiled `$staticprop` came out turned 90 degrees when compiled again, with its collision and attachments.
- Bug fix: The collision mesh was written 90 degrees off the model when its first animations give the root bone no weight.
- Bug fix: The layers of a one-frame sequence came out as `nan`, or as 0. PulseStudio stopped on such a model with "type must be number, but is null".
- Animations that give the root bone no weight are written in its normal pose, so their sequence bounds compile right.
- Decompile a model again if its script came from an older version.
