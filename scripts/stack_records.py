"""F36s. Keep recorded attempts distinct from earlier nominal trials."""
import json
from robot.storage import Budget
from scripts.cloth_report import E,groups,device_report,sources
from scripts.motor_cut import INPUTS,END,check


def report(g,m):
    check(m,g)
    seq=m["clips"]
    lines=["# F36s · placing one free sheet on another","",
        "The [64.4 second cut](stackmotor.json) keeps all three",
        "recordings, including the direct guide speed failure.",
        "Both powered attempts clear the original checks. Neither",
        "repeats the earlier trajectory exactly. Preserve the recorded",
        "files as distinct attempts on the same prepared starts.","",
        "## Setup","",
        "Two flat 160 × 280 mm pieces lie 190 mm apart on the same",
        "uninterrupted horizontal surface. Two 155 mm hands approach",
        "from above using the 44 mm stepped end with 36 mm opening.",
        "At contact, finger motion and both sheets respond to forces.",
        "Use the prescribed wrist motion and scene state from",
        "[F36i](twohands.md), 10 mm grid, order two pressure and",
        "48 kHz. The powered versions use Staged and local timing.",
        "The receiving sheet stays on the table. Pile separation,",
        "garment handling and a continuous fold to stack are open.","",
        "| Cut (s) | Source | Peak speed (mm/s) | Tracked shift (mm) | Hold clearance (mm) | Final center (mm) | Area (%) | Lower drift (mm) | Result |",
        "|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for v in seq:
        start,end=v["cut_s"]
        lines.append(f'| {start:.1f}–{end:.1f} | {v["motor"]} | {v["peak_mm_s"]:.2f} | {v["drift_mm"]:.2f} | '
                     f'{v["clearance_mm"]:.2f} | {v["center_mm"]:.4f} | {100*v["overlap"]:.3f} | '
                     f'{v["lower_mm"]:.5f} | {v["outcome"].title()} |')
    lines+=["","Peak is the faster slide, checked separately from the",
        "powered shaft. Tracked shift is the larger hand's peak",
        "90th percentile material displacement during initial lift.",
        "Area is the common projected area divided by nominal sheet",
        "area. Every overlapping sampled pixel has the placed material",
        "above the receiving surface by at least 1.5 mm. The lower",
        "piece moves upward by at most 1.019 mm. All runs finish",
        "with zero grip force and ≥116 mm retreat. The lower sheet",
        "never registers hand force. The finest overlay grid here",
        "is 0.5 mm. Submillimeter numerical offsets are diagnostic",
        "and cannot predict physical alignment to that precision.","",
        "## What repeated","",
        "Each input, asset digest, event list and outcome matches",
        "its parent. Code revisions differ. Only the guide matches",
        "all common metrics including the sampled-state hash.",
        "Use the same tolerance check as the earlier stack films.",
        "Maximum changes are 0.139 mm center error, 0.230 percentage",
        "points of area and 0.030 mm tracked motion. Keep the",
        "pending mesh, pressure, drive and timing comparison separate.","",
        "| Recording | Original | Common fields changed | Trace equal | Within tolerance |",
        "|---|---|---:|---|---|"]
    for d in seq:
        lines.append(f'| `{d["id"]}` | `{d["source"]}` | {len(d["changed_fields"])} | '
                     f'{d["state_equal"]} | {d["compare"]["within"]} |')
    lines+=["","## Footage","",
        "The original 20 Hz view shows the relative center distance.",
        "The cut adds lower center displacement and the greatest",
        "vertical change on the receiving sheet at the indicated",
        "10 Hz sample. Negative heights show settling. The added",
        "status refers to each completed run. The last image is at",
        "14.75 s. The final metrics use 14.78 s. The manifest lists",
        "the original clips, timing, traces, hashes and cut path.",
        "All videos stay local. If the recordings are available,",
        "use `python -m scripts.motor_cut` to reconstruct the cut",
        "and `python -m scripts.stack_records` for these tables.",
        "An exact-source simulation replay is a new measurement.",
        "Keep it separate from the original film.","",
        *device_report(g["stackmotor"]),*sources({"stackmotor":g["stackmotor"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        groups_=groups(INPUTS)
        m=json.loads(END.read_text())
        check(m,groups_,True)
        (E/"stackmotor.md").write_text(report(groups_,m))
