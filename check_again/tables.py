"""The counting faults of the first audit, tried again on copies of the regression batch. python -m check_again.tables"""
import copy
import json
from pathlib import Path
import tempfile

from score import table

from .show import last


def main():
    lines = last("pkg2-reg11")
    with tempfile.TemporaryDirectory() as d:
        def ask(rows, allow=()):
            path = Path(d) / "x.jsonl"
            path.write_text("".join(json.dumps(x) + "\n" for x in rows))
            try:
                runs, bad = table.load([str(path)], allow)
            except ValueError as error:
                return "refused: " + str(error)[:160]
            rows = table.summary(runs)
            text = table.text(rows, runs, bad)
            return {z["condition"]: (z["with_touch"], z["n"], z["causes"].get("simulation", 0)) for z in rows if z["rooms"] == "all"}, len(bad), text
        print("as it is:", ask(lines)[:2])
        i = next(i for i, x in enumerate(lines) if x["record"]["runs"][1]["delivered_with_touch"])
        j = next(i for i, x in enumerate(lines) if x["record"]["runs"][0]["delivered_with_touch"] and not x["record"]["runs"][1]["delivered_with_touch"])
        gone = lambda k, how: [dict(x, status=how, record=None, error=how) if n == k else x for n, x in enumerate(lines)]
        print("a delivered request times out:", ask(gone(i, "timeout"))[:2])
        print("a request that failed as a first build dies:", ask(gone(j, "error"))[:2])
        print("a file with an old error line before the good one:", ask([dict(lines[0], status="error", record=None, error="died"), *lines])[:2])
        print("a file with the good line before a later error line of the same job:", ask([*lines, dict(lines[0], status="error", record=None, error="died")])[:2])
        for what, change in dict(stepper=lambda r: r.update(stepper="python: no compiler"), legacy=lambda r: r["request"].update(legacy=True),
                                 offset=lambda r: r["request"].update(offset="article"), start=lambda r: r["request"].update(start="plan")).items():
            odd = copy.deepcopy(lines)
            change(odd[2]["record"]["runs"][0])
            out = ask(odd)
            print(f"one row with another {what}:", out if isinstance(out, str) else ("ACCEPTED", out[:2]))
        two = copy.deepcopy(lines)
        for x in two:
            for r in x["record"]["runs"]:
                r["options"] = dict(feel=True, look=True, retry=dict(tries=2, search_s=1.5))
        two[0]["record"]["runs"][1]["metrics"].update(attempts=2, extra_s=7.2)
        text = ask([*lines, *two])[2]
        print("a long controller name in the main table:", next(z for z in text.splitlines() if "retry=" in z and "firstbuild" in z and "all" in z))


if __name__ == "__main__":
    main()
