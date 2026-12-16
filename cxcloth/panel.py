"""Join the registered Grip reports to independent force and geometry readers."""
import argparse
import csv
import hashlib
import io
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent/"results"
NAMES = ("nodes", "stagger", "aim", "deep", "both")


def checked(row, area, force, digest, name, radius):
    cell = name+str(radius)
    site = row["cell"]
    design = site["inputs"]
    expected = dict(end=radius, rule="nodes" if name == "nodes" else "stagger12",
                    aim_mm=radius+3.5 if name in ("aim", "both") else 1.,
                    deeper_mm=.25 if name in ("deep", "both") else 0.)
    p = row["progress"]
    if (design != expected or site["cell"] != cell or not site["program"]["feasible"]
            or row["source"]["batch"] != "cxcloth09" or row["outcome"] != "diagnostic"
            or row["phase"] != "grip" or (p["begin"], p["end"], p["blocks"]) != (37519, 47201, 49)
            or p["restored"]+p["fresh"] != 9682 or row["clock"] != 580920
            or row["archive"]["ticks"] != 9682 or not row["archive_control_ok"]
            or (name == "nodes" and not row["archive"]["exact"])):
        raise ValueError(f"{cell} invalid trajectory or design")
    info = area["input"]
    if (area["batch"] != "cxcloth11" or force["batch"] != "cxcloth12"
            or area["cell"] != cell or force["cell"] != cell or info["cell"] != cell
            or not info["matching_scores"] or info["stage"] != "grip"
            or info["frames"] != 296 or info["fps"] != 25 or not force["interpretable"]):
        raise ValueError(f"{cell} invalid reader")
    for key, value in (("report_sha256", digest), ("chain_sha256", p["chain_sha256"]),
                       ("reactions_sha256", p["reactions_sha256"])):
        if info[key] != value or force[key] != value:
            raise ValueError(f"{cell} mismatched {key}")
    grip, geometry = row["grip"], area["sampled"]
    final, closure = force["late"], area["closure"]
    initial, late = grip["preimpact"], grip["acquisition_50mN"]
    hits = force["acquisition_hits"]
    if (initial["ticks"] != 4978 or grip["closure_ticks"] != 6400 or closure["exchanges"] != 6400
            or geometry["grip_frames"] != 40 or force["grip"]["exchanges"] != 6400
            or final["exchanges"] != 480 or late != final["bilateral"]
            or hits/24 != grip["bite"] or closure["acquired_fraction"] != grip["bite"]
            or bool(hits >= 22) != grip["carry_eligible"]
            or force["grip"]["bilateral"] != grip["bilateral_50mN"]
            or closure["bilateral_50mN"] != grip["bilateral_50mN"]
            or closure["interference_tick"] != row["interference_tick"]
            or force["interference_tick"] != row["interference_tick"]
            or closure["lower_peak_N"] != grip["lower_peak_N"]):
        raise ValueError(f"{cell} incompatible observation windows or scores")
    probe = row["probe"]
    return dict(cell=cell, aim_mm=design["aim_mm"], compression_mm=.85+design["deeper_mm"],
                dropouts_4978=initial["dropouts"][0], peak_out_N=grip["peak_N"][1],
                bilateral_6400=grip["bilateral_50mN"], bilateral_480=late, acquisition_24=hits,
                opposite_480=final["opposed_mN"]["all"], down_480=final["downward_mN"]["all"],
                late_up_lower_mNs=final["up_mNs"][0], late_up_upper_mNs=final["up_mNs"][1],
                body_out_mm=probe["body"]["outward_mm"], edge_out_mm=probe["edge"]["outward_mm"],
                front_peak_up_mm=probe["front_peak_up_mm"], combined_40=len(geometry["combined_ticks"]),
                consecutive=geometry["consecutive"], lift_gap_mm=geometry["lift"]["gap_mm"],
                lift_raised_mm2=geometry["lift"]["raised_mm2"], lower_peak_N=grip["lower_peak_N"],
                margin_mm=p["margin_mm"], interference_tick=row["interference_tick"],
                monitor="|".join(sorted(row["monitor_events"])), report_sha256=digest)


def build(radius, root=ROOT):
    rows, metadata = [], []
    for name in NAMES:
        cell = name+str(radius)
        raw = (root/f"cxcloth09_{cell}_grip.json").read_bytes()
        record = json.loads(raw)
        area, force = [json.loads((root/f"cxcloth{i}_{cell}.json").read_bytes()) for i in (11, 12)]
        rows.append(checked(record, area, force, hashlib.sha256(raw).hexdigest(), name, radius))
        metadata.append((record, area, force))
    base, gather, support = metadata[0]
    for i, (r, a, f) in enumerate(metadata):
        if (any(r[k] != base[k] for k in ("source", "journal", "frame_rate", "block_ticks"))
                or any(r["cell"][k] != base["cell"][k] for k in
                       ("room_sha256", "mesh_sha256", "assets_sha256", "shard_sha256", "reference"))
                or a["source_sha256"] != gather["source_sha256"]
                or f["source_sha256"] != support["source_sha256"]
                or (i > 0 and r["cell"]["sites_sha256"] != metadata[1][0]["cell"]["sites_sha256"])
                or ((i < 2) != (r["cell"]["xyzt_sha256"] == base["cell"]["xyzt_sha256"]))):
            raise ValueError("Unmatched conditions, trajectory, solver or reader")
    if len({r["cell"]["xyzt_sha256"] for r, _, _ in metadata}) != 4:
        raise ValueError("Expected four different commanded paths")
    out = io.StringIO()
    writer = csv.DictWriter(out, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return out.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("radius", choices=(2, 8), type=int)
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    path = ROOT/f"cxcloth09_R{args.radius}.csv"
    report = build(args.radius).encode()
    if args.write:
        with path.open("xb") as out:
            out.write(report)
    if path.read_bytes() != report:
        raise ValueError("Published comparison differs")
    print(path.name, hashlib.sha256(report).hexdigest())


if __name__ == "__main__":
    main()
