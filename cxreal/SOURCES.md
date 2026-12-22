# Stereo port sources

[Gaelium/bimanual-fold at 485dcd9](https://github.com/Gaelium/bimanual-fold/tree/485dcd9c4a4da0171d8552be77c08daddc58a9ed/real)
under [the retained MIT notice](NOTICE.MIT). Read-only retrieval
verified every Git blob. SHA-256 values below cover the original bytes.

```
LICENSE 15c272c2cb164b2b30f6548e08b2261a15986b9b44affd9e1108c1f3a9172bce
real/depth/sgbm.py f3a74210ec8031daa2cb7895c68c9ecfe20c859adfeb027609f6a632b24b6197
real/depth/calibration.py 272248df452315a609d2c18506d79080575b7fed8e7d743ef7b8b133d01fee3e
real/depth/pipeline.py 6bf11f4d6748145c3972a3285a404c4b67a107566e889b9bef71cf7a747afd4e
real/stereo_render/renderer.py 9accf74a25ed1d4574b480a8ebc55aedc8e31d7bdd779d0267dce6df48b759fd
tests/test_depth_frozen.py d91cf9b3742ff6fa0870fc4e8f093c55156c4a6febbb27932b8dbcb688d012cc
tests/test_stereo_render.py 11041a5e976dc5e4ed12403a57044fa192c927d3aeccae36af3c8744e4bb064b
docs/decisions/034-depth-pipeline.md 7d824fa44b846a56b5d36941d59e8a09c9a2bb0843b2ad428f0785db0cba138b
```

`sgbm.py` is the original module without edits. Require parameter
digest `c40d351001c398fcc4e754c26c0bb9d0963a6e90a61657743a344d263c4f10e2`.
Use full two-pass HH, four shifted passes, no refinement. Keep the
128 disparity memory limit. The [port](stereo.py) adapts active
calibration, rectification and disparity-to-depth conversion. It
uses the Codex mount and a midpoint depth map. The donor's fixed
overhead rig, robot arms, crop, height grid, capture service,
appearance distribution and range assumptions are excluded. The
right eye lies along the positive optical x axis, as in the donor
renderer. This source attribution confers no camera qualification.
