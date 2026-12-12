"""Reusable matched evaluations. Preserve discordances, intervals, retries and stopping events."""
from collections import Counter
from dataclasses import dataclass
from itertools import product

from robot.ledger import records
from robot.run import exact_case
from scripts.drive_report import score,wilson
from scripts.floor_report import data


MODES="MEA"


@dataclass
class Group:
    name: str
    label: str
    n: int = 100

    def __post_init__(self):
        self.rows=data(self.name)
        self.modes={mode:[r for r in self.rows if r["mode"]==mode] for mode in MODES}
        self.pairs={}
        for r in self.rows:
            d=self.pairs.setdefault(r["seed"],{})
            assert r["mode"] not in d
            d[r["mode"]]=r
        assert len(self.pairs)==self.n, (self.name,len(self.pairs))
        for seed,twins in self.pairs.items():
            assert set(twins)==set(MODES)
            assert len({r['assets_sha256'] for r in twins.values()})==1, (self.name,seed)
            cases=[exact_case(r) for r in twins.values()]
            for c in cases:
                del c["mode"]
            assert cases[0]==cases[1]==cases[2], (self.name,seed)
        self.interrupted=sum(r['outcome']=='interrupted' for r in records(batch=self.name))
        assert len(list(records(batch=self.name)))==len(self.rows)+self.interrupted

    def failures(self):
        return [r for r in self.rows if r["outcome"]!="pass"]

    def estimate(self,mode):
        g=self.modes[mode]
        success=sum(r["outcome"]=="pass" for r in g)
        return f"{score(g)} ({wilson(success,len(g))})"

    def link(self):
        return f"[{self.label}](configs/{self.name}.json)"

    def agreement(self):
        return Counter("".join("P" if d[k]["outcome"]=="pass" else "F" for k in MODES)
                       for d in self.pairs.values())


def summary(groups):
    lines=["| Route | M with 95% CI | E with 95% CI | A with 95% CI | A extra images | Interventions |",
           "|---|---:|---:|---:|---:|---:|"]
    for g in groups:
        lines.append("| "+g.link()+" | "+" | ".join(g.estimate(k) for k in MODES)+
                     f" | {sum(r['retries']-r['metrics'].get('touch_retries',0) for r in g.modes['A'])} | {sum(r['interventions'] for r in g.rows)} |")
    lines+=["","Intervals are Wilson 95% intervals for one mode and route.",
            "A repeated image is counted separately. There is only one",
            "attempted chore per start and mode. Each triplet has identical",
            "scenario inputs apart from mode and exactly equal model hashes.",
            "These paired trials do not triple the number of independent starts.",
            f"Interrupted records outside the scored attempts total {sum(g.interrupted for g in groups)}.",
            "No excluded failures. P and F below follow M, E, A in that order.",""]
    cols=["".join(s) for s in product("PF",repeat=3)]
    lines+=["| Route | "+" | ".join(cols)+" |","|---|"+"---:|"*len(cols)]
    for g in groups:
        agree=g.agreement()
        lines.append("| "+g.label+" | "+" | ".join(str(agree[k]) for k in cols)+" |")
    return lines


def failure_list(groups):
    lines=["| Route | Failed attempt | Seed | First flag s | All flags | Matched interpretation |",
           "|---|---|---:|---:|---|---|"]
    for g in groups:
        for r in g.failures():
            twin=g.pairs[r["seed"]]
            if r.get("cause")=="simulation":
                kind="simulation"
            elif twin["M"]["outcome"]!="pass":
                kind="reference or mechanics"
            elif twin["E"]["outcome"]!="pass":
                kind="feedback or dynamic sensitivity"
            else:
                kind="observation-dependent outcome"
            times=r.get("event_s",{})
            first=f"{min(times.values()):.3f}" if times else "—"
            file=f"runs/{g.name}.{r['case']//100:04d}.jsonl"
            lines.append(f"| {g.label} | [{r['id']}]({file}) | {r['seed']} | {first} | "
                         f"{', '.join(r['events'])} | {kind} |")
    return lines if len(lines)>2 else ["No scored failures in these groups."]


def link_records(groups):
    lines=["## Source shards",""]
    for g in groups:
        links=[f"[{mode}](runs/{g.name}.{idx:04d}.jsonl)" for idx,mode in enumerate(MODES)]
        lines.append(f"* {g.label} · "+" · ".join(links))
    return lines
