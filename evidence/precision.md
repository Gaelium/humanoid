# Reproduction audit

A row identifies its complete input by configuration digest, ordered grid
and case number. Before schema 3, the display copy could lose the seventh
decimal. Never reconstruct a scenario by copying that field. The replay
command resolves the authoritative inputs and checks the original source.
Every non-interrupted asset below was rebuilt from that source. The last
column counts exact matches of the original uint16 camera image digest.
Moving trials do not log image digests.

| Batch | Rounded display | Verified XML | Verified images |
|---|---:|---:|---:|
| [scan](configs/scan.json) | 200 | 200 | — |
| [staticview](configs/staticview.json) | 200 | 200 | 200 |
| [floorview](configs/floorview.json) | 200 | 200 | 200 |
| [feelswitch](configs/feelswitch.json) | 18 | 18 | — |
| [routepilot](configs/routepilot.json) | 54 | 54 | — |
| [nohandle](configs/nohandle.json) | 6 | 6 | — |
| [localjaw](configs/localjaw.json) | 54 | 54 | — |
| [tripjaw](configs/tripjaw.json) | 6 | 6 | — |
| [stickeval](configs/stickeval.json) | 300 | 300 | — |
| [leveleval](configs/leveleval.json) | 300 | 300 | — |
| [beveleval](configs/beveleval.json) | 300 | 300 | — |

## Alternate footage

The first set of switch videos used rounded starting positions.
They are four separate variants. Their identifiers refer to the exact
inputs that were actually run. The source IDs in that batch specify
intended matches only. All comparisons in the edit use the replacement
series generated from full inputs.

| Variant | Intended source | Late peak mm, variant / source | Full replacement |
|---|---|---:|---|
| jawfilm-0000-64fa34f2 | routepilot-0018-78bf84f7 | 2.602001 / 2.507121 | jawtruth-0000-2a9990e4 |
| jawfilm-0001-6e892469 | localjaw-0018-3391d34c | 0.000672 / 0.000672 | jawtruth-0001-6625f3a1 |
| jawfilm-0002-2928b911 | localjaw-0036-4c23ef39 | 0.000941 / 0.000929 | jawtruth-0002-1cbf7b84 |
| jawfilm-0003-59f05bf8 | tripjaw-0000-09569ede | — / — | jawtruth-0003-982fd409 |

[Alternate file hashes](alternates.json). These camera repeats
contribute zero trials to the aggregate comparisons. Figure regeneration
and replay checksum verification run on the pinned environment.

Run `python -m scripts.audit_precision --holdout` with local originals.
