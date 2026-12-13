"""F38a. Check every wrist solve while repeating the original position loops."""
import json
from scripts.challenges import SCENES,store

PICKS=tuple(range(48,60))+tuple(range(24,36))


BEVEL=tuple(range(72,84))


def cases(picks=PICKS):
    raw=json.loads((SCENES/"reachtools.json").read_text())["cases"]
    for i in picks:
        c=raw[i]
        assert c["model"]=="stand" and c["dt"]==.00025
        yield dict(c,wrist_audit=True,wrist_case=i)


if __name__=="__main__":
    store("wristlimit",dict(common={},cases=list(cases())))
    store("wristbevel",dict(common={},cases=list(cases(BEVEL))))
