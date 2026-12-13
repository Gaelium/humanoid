"""Verify work conjugacy, produce a compact source for historical runs."""
import json
from pathlib import Path
import pprint
import numpy as np

from robot.ledger import ROOT,hash_file
from .audit import BASE,digest,SUPPORT

PUBLIC=Path(__file__).with_name("flex.json")


def inspect(records=None,local=False):
    if records is None:
        records=json.loads(PUBLIC.read_text())
    assert [q["pitch_mm"] for q in records]==[.64,.58]
    for rec in records:
        assert rec["source_sha256"]==hash_file(PUBLIC.with_name("compliance.py"))
        name=rec["key"]
        assert name==f'tab-{round(rec["pitch_mm"]*1000):04d}'
        if local:
            assert hash_file(BASE/"ordered"/(name+".json"))==rec["reference_sha256"]
            assert hash_file(BASE/"shoe"/(name+".npz"))==rec["archive_sha256"]
        for key in SUPPORT:
            stats=rec["solver"][key]
            c=np.array(stats["C_mm_N"])
            np.testing.assert_allclose(c,c.T,atol=1.e-12,rtol=0.)
            assert np.linalg.eigvalsh(c).min()>0.
            assert stats["asymmetry_mm_N"]<1.e-6 and stats["max_discrepancy_mm"]<1.e-6
            assert np.all(np.array(stats["residuals"])<[1.e-6,1.e-4,1.e-7])
            if local:
                with (np.load(BASE/"ordered"/(name+".npz")) as prior,
                      np.load(BASE/"shoe"/(name+".npz")) as source):
                    G=source["G"]
                    assert digest(G)==rec["basis_sha256"]
                    u=source[key]
                    np.testing.assert_allclose(np.einsum("ijk,ljk->il",G,u)/36.,c,atol=1.e-9,rtol=0.)
                    np.testing.assert_allclose(u[0],-prior[key][1],atol=1.e-6,rtol=0.)
                    np.testing.assert_allclose(u[0]+u[1],-prior[key][2],atol=1.e-6,rtol=0.)
    return records


def source():
    latest=inspect()[-1]["solver"]
    d={k:latest[k]["C_mm_N"] for k in SUPPORT}
    return ('"""F40l translational equivalent compliance in mm/N from hardware.fea.seat_source."""\n'
             f'DIGEST="{hash_file(PUBLIC)}"\n'
             'FLEX='+pprint.pformat(d,sort_dicts=True,width=102)+'\n')


if __name__=="__main__":
    print(source(),end="")
