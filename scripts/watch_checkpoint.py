"""Build a local, offline viewing guide from the published clip manifests."""
import argparse
from html import escape
import json
import re

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from scripts.compare_homes import rows,classify


E=ROOT/"evidence"
LOCAL=ROOT/".local"
OUT=LOCAL/"checkpoint-01.html"
MARKER="<!doctype html>\n<!-- household robot checkpoint 01 -->"
STYLE="""
*{box-sizing:border-box} body{font:16px/1.54 system-ui,sans-serif;color:#172f40;background:#f2f5f3;margin:0}
main{max-width:1220px;margin:auto;padding:28px clamp(18px,4vw,54px) 72px}
h1,h2,h3{line-height:1.18;margin:0 0 .4em}h1{font-size:clamp(32px,5vw,58px);letter-spacing:-.045em}
h2{font-size:28px;margin-top:1.6em;padding-top:14px;border-top:1px solid #a6bcb9}
h3{font-size:21px} p{margin:.25rem 0 .9rem;max-width:75ch} .group{color:#13675e;font-weight:700}
nav{display:flex;flex-wrap:wrap;gap:8px;margin:22px 0} a{color:#00685e;text-underline-offset:3px}
nav a{padding:.45em .8em;background:#163748;color:white;border-radius:4px;text-decoration:none}
a:hover,a:focus{background:#ffedb6;color:#112f3d}
.scores{display:flex;gap:8px;flex-wrap:wrap;margin:20px 0 10px}.scores>div{padding:10px 15px;background:#dfede8;color:#14534b;flex:1 0 140px}
.scores>div:last-child{background:#163748;color:white}.scores strong{display:block;font-size:22px;font-variant-numeric:tabular-nums}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(425px,100%),1fr));gap:20px}
article{background:#fff;overflow:hidden;border:1px solid #d8e4e1;border-radius:6px}
section{scroll-margin-top:15px}video{display:block;width:100%;aspect-ratio:16/9;background:#102836}
.copy{padding:16px 20px 18px}.meta{font-size:13px;font-weight:650;color:#435e6e}
.bad{color:#9c351a}.good{color:#016c51}.missing{background:#e0ece8;padding:20px;font-size:15px}
code{font-size:13px;overflow-wrap:anywhere}details{margin-top:.7rem}
summary{color:#00685e;cursor:pointer;font-size:14px}small{color:#435e6e}
"""
GROUPS=(
    ("overview","Integrated demonstrations","Start with the uninterrupted kitchen sequence. Reels combine multiple trials."),
    ("unseen","Unfamiliar household requests","Predetermined execution samples with exact scene information. Credit includes preflight, clearance and support load."),
    ("sensing","Perception and recovery","Synthetic depth with known categories. Inspect the nearby wall and then the first contact after object motion."),
    ("cloth","Ordinary-surface cloth contact","Empty hands and known geometry. The cloth model is uncalibrated. A held edge is only a pickup test."),
)


def manifest(name):
    return json.loads((E/(name+".json")).read_text())


def transfer_note(row,score):
    if row["mode"]!="E" or not score["ran"] or score["stage"]!=row["stage"]:
        raise ValueError("Recording and published transfer result disagree")
    stage=score["stage"]
    if stage=="load":
        text=(f"The transfer finished. At {float(row['t_peak']):.3f} s during {row['phase'].lower()}, "
              f"support load reached {float(row['peak_N']):.3f} N over weight. The limit is 10 N.")
    elif stage=="predicted":
        text=("Predicted interference. "+
              {"homesone-0302-004ce36b":"Watch the belt case meet the overhead cabinet at 6.57 s.",
               "homesone-0307-1ac2d9ff":"The pad strikes neighboring clutter at 14.395 s."}.get(
                   row["run"],"Check the first contact pair in the record."))
    elif row["task"] in ("scrubber","palmbrush"):
        text=f"The loaded stroke was {float(row['stroke_mm']):.1f} mm. The gate requires 120 mm."
    else:
        text="All registered gates met."
        if not score["four"]:
            text+=" This motion misses the stricter 4 mm threshold."
    gap=float(row["screen_mm"])
    return text+f" Screened gap {gap:.2f} mm. Seed {row['seed']}."


def transfer_summary():
    counts={}
    for row in rows(E):
        if row["mode"]!="E":
            continue
        item=counts.setdefault(row["cell"],[0,0])
        item[0]+=classify(row)["credited"]
        item[1]+=1
    cells={"same":"Familiar","item":"New item","room":"New room","both":"Both new"}
    if set(counts)!=set(cells) or any(v[1]!=375 for v in counts.values()):
        raise ValueError("Incomplete G7 set")
    totals=[sum(col) for col in zip(*counts.values(),strict=True)]
    counts["all"]=totals
    cells["all"]="Total"
    body="".join(f'<div>{title}<strong>{counts[k][0]:,} / {counts[k][1]:,}</strong></div>'
                 for k,title in cells.items())
    return ('<div class="scores">'+body+'</div>'
            '<p>All delayed-control requests, including refusals. The route screen tops out at 4 mm. '
            'Nine selected films follow. <a href="../evidence/figures/unseen.svg">Compare all 15 actions</a>.</p>')


def entries():
    def chosen(group,study,title,note,ident=None,credit=None):
        payload=manifest(study)
        data=payload if ident is None else payload[ident]
        return group,study,title,note,data,credit
    yield chosen("overview","twinfilm","Drawer, block, cup",
                 "One continuous execution. Watch the first arm release the drawer before the other enters.",0,True)
    yield chosen("overview","twin_cut","The integrated robot",
                 "The kitchen sequence and selected actions, including a collision and lost wipe contact.")
    yield chosen("overview","sight_cut","What one depth frame misses",
                 "Known geometry and estimated geometry side by side on development starts.")
    yield chosen("overview","retry_cut","An object moves after observation",
                 "At 116.97 s the cup approach crosses the support limit before the closing command.")
    if (E/"unseenfilm.json").exists():
        indexed={r["run"]:r for r in rows(E)}
        for index,item in enumerate(manifest("unseenfilm")):
            row=indexed[item["source"]]
            score=classify(row)
            label={"scrubber":"Rigid sponge","palmbrush":"Handled brush","bin":"Two-hand bin"}.get(row["task"],row["task"].title())
            cells={"item":"changed item","room":"changed room","both":"both changed","same":"familiar range"}
            note=transfer_note(row,score)
            yield chosen("unseen","unseenfilm",label+" · "+cells[row["cell"]],note,index,bool(score["credited"]))
    for i in (1,2):
        yield chosen("sensing","sidefilm","Plate · "+("target alone" if i==1 else "with near sides"),
                     "The same image and target estimate. The side model changes deployment.",i,i==2)
    yield chosen("sensing","retryfilm","Cup · retreat and retry",
                 "One retry without a reset. Final placement alone conceals the support failure.",10,False)
    yield chosen("sensing","parkview","Cup · updated view after parking",
                 "A second observation before approach. Disturbances after parking remain open.",0,True)
    if (E/"contactfilm.json").exists():
        for i,item in enumerate(manifest("contactfilm")):
            task={"pile":"Mixed pile","towel":"Table towel","sock":"Floor sock"}[item["task"]]
            desc="Native flex" if item["native"] else "Coupled shell"
            note=f"{desc}, {item['local_pitch_mm']:g} mm near the grasp."
            if item["events"]:
                note+=" Recorded flags — "+", ".join(item["events"])+"."
            yield chosen("cloth","contactfilm",task+" · "+item["tip"],note,i,item["outcome"]=="pass")


def local_video(item,strict):
    file=ROOT/item["file"]
    if not file.resolve().is_relative_to(LOCAL.resolve()) or file.suffix!=".mp4":
        raise ValueError("Expected local film")
    if file.exists():
        if hash_file(file)!=item["sha256"]:
            raise ValueError(f"Original differs from published digest {file.name}")
        return str(file.relative_to(LOCAL)),False
    if strict:
        raise FileNotFoundError(file.name)
    if "id" in item:
        ident=item["id"]
        if not re.fullmatch("[a-z0-9_-]+",ident):
            raise ValueError("Unexpected run ID")
        base=LOCAL/"clips"/ident
        replay=base.with_suffix(".mp4")
        if replay.is_file() and base.with_suffix(".json").is_file() and base.with_suffix(".csv").is_file():
            data=json.loads(base.with_suffix(".json").read_text())
            trace=base.with_suffix(".csv")
            if (data["replay"] and data["id"]==ident and data["frames"]==item["frames"] and
                    data["fps"]==item["fps"] and data["sha256"]==hash_file(replay) and
                    data["trace_sha256"]==hash_file(trace)==item["trace_sha256"]):
                return str(replay.relative_to(LOCAL)),True
    return None,False


def card(entry,strict):
    _,study,title,note,item,credit=entry
    src,replay=local_video(item,strict)
    ident=item.get("id")
    runner="bash scripts/gpu-run.sh" if study=="contactfilm" and not item["native"] else "python -m robot.run"
    command=f"{runner} replay {ident} --capture" if ident else ""
    seconds=item["frames"]/item["fps"]
    origin="Replay" if replay else "Original" if ident else "Edited reel"
    if not src:
        origin="Original unavailable" if ident else "Edit unavailable"
    status="" if credit is None else (' · <span class="good">Pass</span>' if credit else ' · <span class="bad">Miss</span>')
    if src:
        player=f'<video aria-label="{escape(title)}" preload="metadata" controls playsinline src="{escape(src)}"></video>'
        download=f'<a href="{escape(src)}">Open movie</a> · '
    else:
        player='<div class="missing">Original stays on the source laptop. '+(
            "Use the recording command below to create a separate replay." if ident else "See the tracked edit list for the sources.")+'</div>'
        download=""
    sources=f'<small>{escape(ident)} ← {escape(item["source"])}</small>' if ident else ""
    replay_line=f'<details><summary>Regenerate as replay</summary><code>{escape(command)}</code></details>' if command else ""
    return f"""<article id="{escape(ident or study)}">{player}<div class="copy">
<p class="meta">{origin} · {seconds:.2f} s · {item['fps']} Hz{status}</p>
<h3>{escape(title)}</h3><p>{escape(note)}</p>
{download}<a href="../evidence/{study}.json">Manifest</a><br>{sources}{replay_line}</div></article>"""


def render(strict=False):
    library=list(entries())
    page=[MARKER,'<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">',
          '<title>Household manipulation · Checkpoint 01</title><style>'+STYLE+'</style></head><body><main id="top">',
          '<p class="group">HOUSEHOLD MANIPULATION &nbsp; / &nbsp; 01 &nbsp; / &nbsp; SIMULATION</p>',
          '<h1>What the robot can reach, hold and release</h1>',
          '<p>Selected motions, including failures. Every trial uses synthetic objects. The selected films do not estimate success rates. See the <a href="../BENCHMARKS.md">protocol and denominators</a>.</p>',
          '<nav>']
    used=[g for g in GROUPS if any(item[0]==g[0] for item in library)]
    if strict:
        sizes=tuple(sum(entry[0]==k for entry in library) for k,_,_ in GROUPS)
        if sizes!=(4,9,4,6):
            raise ValueError(f"Expected all 23 checkpoint entries, got {sizes}")
    for key,title,note in used:
        page.append(f'<a href="#{key}">{escape(title)}</a>')
    page.append('</nav>')
    for key,title,note in used:
        page.append(f'<section id="{key}"><h2>{escape(title)}</h2><p>{escape(note)}</p>')
        if key=="unseen":
            page.append(transfer_summary())
        page.append('<div class="grid">')
        page.extend(card(item,strict) for item in library if item[0]==key)
        page.append('</div></section>')
    page.append('<p><a href="#top">Back to top</a> · <a href="../evidence/index.md">Evidence index</a></p></main></body></html>')
    return "\n".join(page)+"\n"


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--originals",action="store_true",help="Require the complete local selection with original checksums")
    args=p.parse_args()
    with Budget().reserve(20_000_000,"optional"):
        if OUT.exists() and not OUT.read_text().startswith(MARKER):
            raise ValueError("Existing file is outside this generator")
        body=render(args.originals)
        atomic(OUT,body)
        print(OUT.relative_to(ROOT),body.count("<video "),"movies available,",body.count("<article "),"entries")
