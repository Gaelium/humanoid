"""Builds the compact tracked summary of cloth round 2 from the local result tables.

    python -m fable.cloth.report2            # prints the gate table
    python -m fable.cloth.report2 --write    # also writes fable/evidence/fxcloth02.json

Reads `.local/fable/cloth2/*.jsonl` (rows written by `bench2`), keeps the last row per
configuration (re-runs replace earlier rows; every row stays in the local table), evaluates the
gates declared in the notes and writes numbers only: no paths, no host names.
Evaluation class M (simulation).  numpy only.
"""
import argparse
import json
import math
import os

import numpy as np

OUT = os.path.join(".local", "fable", "cloth2")
EVIDENCE = os.path.join("fable", "evidence", "fxcloth02.json")
ROUND1 = dict(solver="Newton SolverVBD 'vbd-pot' (float32, 2 sweeps x 10 substeps)", release_lag_rel=1.40,
              sliding_accel_over_coulomb=.18, towel_strain=[.016, .157], towel_wall_per_sim={"5": 15.3, "2.5": 116.7},
              four_layer_30kPa_crossings=35)


def rows(test, formal=True):
    path = os.path.join(OUT, test + ".jsonl")
    if not os.path.exists(path):
        return []
    out = [json.loads(l) for l in open(path)]
    if formal:
        out = [r for r in out if not str(r.get("tag", "")).startswith("dev")]
    return out


def last(rs, *keys):
    """Last row per key tuple, in first-seen order."""
    d = {}
    for r in rs:
        d[tuple(json.dumps(r.get(k), sort_keys=True) for k in keys)] = r
    return list(d.values())


def r3(v, n=4):
    if isinstance(v, (list, tuple)):
        return [r3(t, n) for t in v]
    if isinstance(v, float):
        return float("%.*g" % (n, v)) if math.isfinite(v) else None
    return v


def telemetry(rs):
    t = [r.get("telemetry") or {} for r in rs]
    temp = [x["temp_c"] for x in t if x.get("temp_c") is not None]
    mem = [x["device_mib"] for x in t if x.get("device_mib") is not None]
    util = [x["util_mean_pct"] for x in t if x.get("util_mean_pct") is not None]
    return dict(peak_temp_c=max(temp) if temp else None, peak_device_mib=max(mem) if mem else None,
                mean_util_pct=r3(float(np.mean(util))) if util else None, rows=len(rs))


def compare_hang(a, b):
    pa, pb = (os.path.join(OUT, "hang_%s.npy" % t) for t in (a, b))
    if not (os.path.exists(pa) and os.path.exists(pb)):
        return None
    d = np.linalg.norm(np.load(pa) - np.load(pb), axis=1)
    return dict(rms_mm=r3(float(np.sqrt((d ** 2).mean())) * 1e3), max_mm=r3(float(d.max()) * 1e3))


def spearman(a, b):
    ra, rb = (np.argsort(np.argsort(v)).astype(float) for v in (a, b))
    return float(np.corrcoef(ra, rb)[0, 1])


def wilson(k, n, z=1.96):
    if n == 0:
        return [None, None]
    p = k / n
    c = p + z * z / (2 * n)
    w = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))
    return [r3((c - w) / (1 + z * z / n)), r3((c + w) / (1 + z * z / n))]


# ------------------------------------------------------------------------------- gates A


def g1a():
    rs = last(rows("cantilever"), "kind", "pitch_mm", "overhang_mm")
    if not rs:
        return None
    tab = {}
    for r in rs:
        tab.setdefault(r["kind"], {}).setdefault("%g" % r["pitch_mm"], {})["%g" % round(r["overhang_mm"])] = r["rel_err"]
    worst25 = max(abs(v) for k in tab for v in tab[k].get("2.5", {}).values())
    change = 0.
    for k in tab:
        a, b = tab[k].get("2.5", {}), tab[k].get("1.25", {})
        for L in a:
            if L in b:
                change = max(change, abs((1. + b[L]) / (1. + a[L]) - 1.))
    ok = worst25 < .10 and change < .05
    return dict(result="pass" if ok else "fail", gate="every overhang within 10 % at 2.5 mm; < 5 % change 2.5 -> 1.25 mm",
                worst_abs_rel_err_2p5mm=r3(worst25), worst_change_2p5_to_1p25=r3(change),
                rel_err={k: {p: r3(v) for p, v in tab[k].items()} for k in tab},
                not_converged_solves=int(max(r["not_converged"] for r in rs)), telemetry=telemetry(rs))


def g1b():
    rs = last(rows("release"), "dt", "pitch_mm")
    if not rs:
        return None
    tab = {("%g" % (r["dt"] * 1e3)): r for r in rs if abs(r["pitch_mm"] - 2.5) < 1e-9}
    base = tab.get("2")
    fine = tab[min(tab, key=float)]
    return dict(result="pass" if abs(base["rel_err"]) < .2 else "fail",
                gate="t90 within 20 % of the float64 explicit reference (75.1 ms)",
                t90_ms={k: r3(v["t90_s"] * 1e3) for k, v in tab.items()},
                rel_err={k: r3(v["rel_err"]) for k, v in tab.items()},
                rel_to_own_finest_dt=r3(base["t90_s"] / fine["t90_s"] - 1.),
                peak_drop_mm={k: r3(v["peak_drop_mm"]) for k, v in tab.items()}, peak_ref_mm=44.43,
                wall_per_sim={k: r3(v["wall_per_sim"]) for k, v in tab.items()},
                round1_rel_err=ROUND1["release_lag_rel"], telemetry=telemetry(rs))


def g2(pinch=0.):
    rs = [r for r in last(rows("hang"), "kind", "pitch_mm", "dt", "pinch_mm") if abs(r["pinch_mm"] - pinch) < 1e-9]
    if not rs:
        return None
    sfx = "_pinch%g" % pinch if pinch > 0. else ""
    cmp = dict(pitch_5_vs_2p5=compare_hang("ipn_hex0_p5_dt2" + sfx, "ipn_hex0_p2.5_dt2" + sfx),
               pitch_10_vs_5=compare_hang("ipn_hex0_p10_dt2" + sfx, "ipn_hex0_p5_dt2" + sfx),
               dt_2_vs_1_at_2p5=compare_hang("ipn_hex0_p2.5_dt2" + sfx, "ipn_hex0_p2.5_dt1" + sfx),
               dt_2_vs_1_at_5=compare_hang("ipn_hex0_p5_dt2" + sfx, "ipn_hex0_p5_dt1" + sfx),
               hex0_vs_hex90_at_2p5=compare_hang("ipn_hex0_p2.5_dt2" + sfx, "ipn_hex90_p2.5_dt2" + sfx))
    strain = max(r["peak_strain_run"] for r in rs)
    need = [cmp["pitch_5_vs_2p5"], cmp["dt_2_vs_1_at_2p5"]]
    if any(c is None for c in need):
        res = "open"
    else:
        res = "pass" if all(c["rms_mm"] < 1. for c in need) and strain < .02 else "fail"
    return dict(result=res, gate="RMS change < 1 mm between the two finest pitches and the two finest time steps; strain < 2 %",
                comparisons=cmp, peak_strain_run=r3(strain),
                runs=[dict(kind=r["kind"], pitch_mm=r["pitch_mm"], dt_ms=r["dt"] * 1e3, depth_mm=r3(r["depth_mm"]),
                           peak_strain_run=r3(r["peak_strain_run"]), drift_last_s_rms_mm=r3(r["drift_last_s_rms_mm"]),
                           vmax_end=r3(r["vmax_end"]), wall_per_sim=r3(r["wall_per_sim"]), vertices=r["vertices"],
                           not_converged=r["stats"]["not_converged"]) for r in rs], telemetry=telemetry(rs))


def g3():
    rs = rows("friction")
    if not rs:
        return None, None
    single = [r for r in rs if not r.get("summary")]
    for r in single:
        r.setdefault("pitch_mm", 2.5)
    # thresholds: per pair and pitch, from the last run of every angle (dt 2 ms unless stated)
    thr, ok = {}, True
    for pair, mu in (("table", .4), ("cloth", .5)):
        for pitch in (5., 2.5):
            for dt in (2e-3, 1e-3):
                sel = last([r for r in single if r["pair"] == pair and abs(r["mu_set"] - mu) < 1e-9
                            and abs(r["pitch_mm"] - pitch) < 1e-9 and abs(r["dt"] - dt) < 1e-9], "tan")
                hold = [r["tan"] for r in sel if not r["slipping"]]
                slip = [r["tan"] for r in sel if r["slipping"]]
                if not hold or not slip:
                    continue
                good = max(hold) < min(slip)
                t = .5 * (max(hold) + min(slip))
                thr["%s_%gmm_dt%gms" % (pair, pitch, dt * 1e3)] = dict(
                    mu_set=mu, max_hold=r3(max(hold)), min_slip=r3(min(slip)), threshold=r3(t), error=r3(t - mu),
                    monotone=good, largest_hold_creep_mm_per_s=r3(max(r["v_late"] for r in sel if not r["slipping"]) * 1e3))
                ok = ok and good and abs(t - mu) <= .03
    need = ["table_5mm_dt2ms", "cloth_5mm_dt2ms"]
    res = "open" if any(k not in thr for k in need) else ("pass" if ok else "fail")
    g = dict(result=res, gate="slip threshold within 0.03 in tan(theta); 60 mm patch, 5 mm hex (2.5 mm also run)", thresholds=thr)
    sel = last(single, "pair", "mu_set", "tan", "dt", "pitch_mm")
    slide = [r for r in sel if r["slipping"] and r["mu_set"] > 0. and (r["pair"] == "table" or r["travel_mm"] < 280.)]
    off = [r for r in single if r["pair"] == "cloth" and r["mu_set"] > 0. and r["travel_mm"] >= 280.]
    free = [r for r in sel if r["mu_set"] == 0.]
    worst = max(abs(r["mu_eff"] - r["mu_set"]) for r in slide)
    worst_free = max(abs(r["accel"] / (9.81 * math.sin(math.atan(r["tan"]))) - 1.) for r in free) if free else None
    ok2 = worst <= .03 and worst_free is not None and worst_free <= .02
    g2_ = dict(result="pass" if ok2 else "fail", gate="mu_eff within 0.03 of the set value while sliding; frictionless slide within 2 % of g sin(theta)",
               worst_mu_eff_error=r3(worst), frictionless_rel_error=r3(worst_free), sliding_runs=len(slide),
               sliding=[dict(pair=r["pair"], pitch_mm=r["pitch_mm"], tan=r3(r["tan"]), dt_ms=r["dt"] * 1e3, mu_eff=r3(r["mu_eff"]),
                             accel_over_coulomb=r3(r["accel_ratio"]), travel_mm=r3(r["travel_mm"]),
                             not_converged_steps=r["stats"]["not_converged"]) for r in slide],
               frictionless=[dict(pair=r["pair"], pitch_mm=r["pitch_mm"], tan=r3(r["tan"]),
                                  accel_over_g_sin=r3(r["accel"] / (9.81 * math.sin(math.atan(r["tan"]))))) for r in free],
               excluded_ran_off_the_base=[dict(pitch_mm=r["pitch_mm"], tan=r3(r["tan"]), travel_mm=r3(r["travel_mm"]),
                                               accel_over_coulomb=r3(r["accel_ratio"])) for r in off],
               round1_accel_over_coulomb=ROUND1["sliding_accel_over_coulomb"], telemetry=telemetry(single))
    return g, g2_


def g4a():
    rs = last(rows("fold"), "kind", "pitch_mm", "dt", "pressure_Pa")
    if not rs:
        return None
    ok = all(r["max_crossings"] == 0 and r["final_crossings"] == 0 and r["order_violations"] == 0 and r["layered_probes"] > 0
             for r in rs)
    return dict(result="pass" if ok else "fail",
                gate="zero crossings in every audit (round-1 audit + exact recheck), facing alternation on every layered probe",
                runs=[dict(kind=r["kind"], pitch_mm=r["pitch_mm"], dt_ms=r["dt"] * 1e3, pressure_Pa=r["pressure_Pa"],
                           crossings_exact_max=r["max_crossings"], crossings_raw_max=r.get("audit_raw_max"),
                           raw_pairs_min_separation_mm=r3(r.get("audit_raw_min_separation_mm")), audits=r["audits"],
                           layered_probes=r["layered_probes"], order_ok=r["order_ok"], peak_strain=r3(r["peak_strain"]),
                           loop_height_mm=r3(r["loop_height_mm"]), wall_per_sim=r3(r["wall_per_sim"]),
                           newton_per_step=r3(r["newton_per_step"]), not_converged_steps=r["stats"]["not_converged"],
                           steps=r["steps"], min_pair_distance_mm=r3(r["stats"]["min_dist"] * 1e3)) for r in rs],
                telemetry=telemetry(rs))


def g4b():
    rs = last(rows("stack"), "pitch_mm", "dt", "pressure_Pa")
    if not rs:
        return None
    full = lambda v: v[0] == v[1] and v[1] > 0
    ok = all(r["max_crossings"] == 0 and r["final_crossings"] == 0 and full(r["order_rest"]) and full(r["order_pinch"])
             and full(r["order_after"]) and full(r["order_lower_after_lift"]) for r in rs)
    return dict(result="pass" if ok else "fail", gate="zero crossings; label order on 81 probes at rest / pinched / after / lower three after lift",
                runs=[dict(pressure_Pa=r["pressure_Pa"], crossings_exact_max=r["max_crossings"],
                           crossings_raw_max=r.get("audit_raw_max"), audits=r["audits"],
                           order=[r["order_rest"], r["order_pinch"], r["order_after"], r["order_lower_after_lift"]],
                           pinch_gaps_mm=r3(r["pinch_gaps_mm"]), peak_strain=r3(r["peak_strain"]),
                           lower_xy_shift_mm=r3(r["lower_xy_shift_mm"]), wall_per_sim=r3(r["wall_per_sim"]),
                           not_converged_steps=r["stats"]["not_converged"], steps=r["steps"],
                           min_pair_distance_mm=r3(r["stats"]["min_dist"] * 1e3)) for r in rs],
                round1_crossings_at_30kPa=ROUND1["four_layer_30kPa_crossings"], telemetry=telemetry(rs))


# ------------------------------------------------------------------------------- towel, B, C


def towel():
    rs = last(rows("towel"), "path", "pitch_mm", "dt", "speed", "a", "kind")
    if not rs:
        return None, None
    runs = []
    for r in rs:
        g = r["gate_G6"]
        runs.append(dict(path=r["path"], a_mm=r["a"] * 1e3, pitch_mm=r["pitch_mm"], dt_ms=r["dt"] * 1e3, speed=r["speed"],
                         gate=g, crossings_exact_max=r["max_crossings"], crossings_raw_max=r.get("audit_raw_max"),
                         audits=len(r["audits"]), layered_probes=r["layered_probes"], order_violations=r["order_violations"],
                         peak_strain=r3(r["peak_strain_run"]), thrown_mm=r3(r["thrown_mm"]),
                         edge_mean_mm=r3(r["edge_alignment"]["mean_mm"]), edge_max_abs_mm=r3(r["edge_alignment"]["max_abs_mm"]),
                         edge_skew_mm=r3(r["edge_alignment"]["skew_mm"]), lower_half_drag_mm=r3(r["lower_half_drag_mm"]),
                         loop_height_mm=r3(r["loop_height_mm"]), energy_drift_rel=r3(r["energy_drift_rel"]),
                         membrane_peak_over_weight_cm=r3(r["membrane_peak_over_weight_cm"]),
                         wall_per_sim=r3(r["wall_per_sim"]), wall_per_sim_carry=r3(r["wall_per_sim_carry"]),
                         sim_s=r3(r["sim_s"]), wall_s=r3(r["wall_s"]), vertices=r["vertices"],
                         newton_per_step=r3(r["newton_per_step"]), cg_per_newton=r3(r["cg_per_newton"]),
                         not_converged_steps=r["stats"]["not_converged"], steps=r["steps"],
                         ls_fail=r["stats"]["ls_fail"], kin_blocked=r["stats"]["kin_blocked"]))
    slack = [r for r in runs if r["path"] == "jhang" and abs(r["a_mm"] - 15.) < 1e-6]      # the declared gate runs
    controls = [r for r in runs if r not in slack]
    ok = bool(slack) and all(r["gate"]["all"] for r in slack)
    have = {(r["pitch_mm"], r["speed"]) for r in slack}
    res = "pass" if ok else "fail"

    def pick(pitch, dt, speed):
        return next((r for r in slack if r["pitch_mm"] == pitch and abs(r["dt_ms"] - dt) < 1e-9 and r["speed"] == speed), None)
    conv = []
    for sp in sorted({r["speed"] for r in slack}):
        a, b, c = pick(5., 2., sp), pick(2.5, 2., sp), pick(5., 1., sp)
        for other, what in ((b, "5 -> 2.5 mm"), (c, "dt 2 -> 1 ms at 5 mm")):
            if a and other:
                conv.append(dict(speed=sp, what=what, edge_mean_mm=[a["edge_mean_mm"], other["edge_mean_mm"]],
                                 edge_mean_change_mm=r3(other["edge_mean_mm"] - a["edge_mean_mm"]),
                                 lower_half_drag_mm=[a["lower_half_drag_mm"], other["lower_half_drag_mm"]],
                                 loop_height_mm=[a["loop_height_mm"], other["loop_height_mm"]],
                                 peak_strain=[a["peak_strain"], other["peak_strain"]]))
    g6 = dict(result=res, gate="zero crossings; all layered probes alternate; peak strain < 2 %; not thrown (<= 5 mm); alignment reported",
              gate_runs="path jhang (vertical hang), a = 15 mm, reach 1.5 mm",
              gate_runs_passing="%d/%d" % (sum(r["gate"]["all"] for r in slack), len(slack)),
              configurations=sorted(have), runs=slack, controls=controls, convergence=conv,
              round1_strain_range=ROUND1["towel_strain"],
              telemetry=telemetry(rs))
    cost = {}
    for r in slack:
        if abs(r["dt_ms"] - 2.) < 1e-9:
            cost.setdefault("%g" % r["pitch_mm"], []).append(r["wall_per_sim"])
    g5 = dict(result="reported", gate="wall s per simulated s on the towel at 5 mm and 2.5 mm against round 1",
              wall_per_sim={k: dict(min=r3(min(v)), max=r3(max(v)), mean=r3(float(np.mean(v))), runs=len(v)) for k, v in cost.items()},
              round1_wall_per_sim=ROUND1["towel_wall_per_sim"],
              ratio_to_round1={k: r3(float(np.mean(v)) / ROUND1["towel_wall_per_sim"][k]) for k, v in cost.items()
                               if k in ROUND1["towel_wall_per_sim"]})
    return g6, g5


def drape():
    allrows = rows("drape")
    # rows before the disc-mesh fix (no "meshfix" tag) are superseded: the lattice stopped short of
    # the sample rim (14 of 3,330 vertices missing at 5 mm, 631 of 13,187 at 2.5 mm)
    old = [r for r in allrows if r.get("tag") != "meshfix"]
    rs = last([r for r in allrows if r.get("tag") == "meshfix"], "fabric", "model", "pitch_mm", "seed", "self_contact",
              "shear_scale", "dt")
    if not rs:
        return None
    out = {}
    for model in sorted({r["model"] for r in rs}):
        for pitch in sorted({r["pitch_mm"] for r in rs if r["model"] == model}):
            sel = [r for r in rs if r["model"] == model and r["pitch_mm"] == pitch and r["seed"] == 0
                   and r.get("shear_scale", 1.) == 1.]
            sel = last(sel, "fabric")
            if len(sel) < 3:
                continue
            err = np.array([r["predicted_dc"] - r["measured_dc"] for r in sel])
            within = int((np.abs(err) <= .05).sum())
            rho = spearman([r["measured_dc"] for r in sel], [r["predicted_dc"] for r in sel])
            out["%s_%gmm" % (model, pitch)] = dict(
                fabrics=len(sel), within_0p05=within, within_ci95=wilson(within, len(sel)),
                mean_error=r3(float(err.mean())), mean_abs_error=r3(float(np.abs(err).mean())),
                max_abs_error=r3(float(np.abs(err).max())), spearman=r3(rho),
                passes=bool(within >= math.ceil(2. * len(sel) / 3.) and rho > .8),
                rows=[dict(fabric=r["fabric"], measured=r["measured_dc"], predicted=r3(r["predicted_dc"]),
                           error=r3(r["predicted_dc"] - r["measured_dc"]), folds_predicted=r["folds"],
                           crossings=r["crossings"], self_contact=r["self_contact"]) for r in sel])
    seeds = {}
    for r in rs:
        if r["model"] == "ortho" and r.get("shear_scale", 1.) == 1.:
            seeds.setdefault("%s_%gmm" % (r["fabric"], r["pitch_mm"]), {})[str(r["seed"])] = r3(r["predicted_dc"])
    seeds = {k: v for k, v in seeds.items() if len(v) > 1}
    mesh = {}
    for r in rs:
        if r["model"] == "ortho" and r["seed"] == 0 and r.get("shear_scale", 1.) == 1.:
            mesh.setdefault(r["fabric"], {})["%g" % r["pitch_mm"]] = r
    conv = [dict(fabric=f, measured=v["5"]["measured_dc"], predicted_5mm=r3(v["5"]["predicted_dc"]),
                 predicted_2p5mm=r3(v["2.5"]["predicted_dc"]),
                 change=r3(v["2.5"]["predicted_dc"] - v["5"]["predicted_dc"]),
                 error_2p5mm=r3(v["2.5"]["predicted_dc"] - v["2.5"]["measured_dc"]),
                 folds=[v["5"]["folds"], v["2.5"]["folds"]], crossings_2p5mm=v["2.5"]["crossings"])
            for f, v in sorted(mesh.items()) if "5" in v and "2.5" in v]
    main = out.get("ortho_5mm")
    return dict(result=("pass" if main["passes"] else "fail") if main else "open",
                gate="predicted Cusick drape coefficient within 0.05 of the measured mean for >= 2/3 of the fabrics and Spearman > 0.8; no parameter fitted",
                source="Petrak et al. 2021, Materials 14(21) 6259, doi 10.3390/ma14216259, Tables 1-3 (typed from the publisher's web page, 2026-12-13)",
                test="circular sample 300 mm on a 180 mm disc, as in the source", models=out, seed_scatter=seeds,
                mesh_convergence=conv,
                mesh_converged=bool(conv) and all(abs(c["change"]) <= .01 for c in conv),
                not_converged_steps=[min(r["stats"]["not_converged"] for r in rs), max(r["stats"]["not_converged"] for r in rs)],
                steps_per_run=int(np.median([r["steps"] for r in rs])),
                peak_strain=[r3(min(r["peak_strain"] for r in rs)), r3(max(r["peak_strain"] for r in rs))],
                superseded_rows_from_defective_mesh=[dict(fabric=r["fabric"], model=r["model"], pitch_mm=r["pitch_mm"],
                                                          predicted=r3(r["predicted_dc"]), vertices=r["vertices"],
                                                          audit_refused=bool(r["crossings"] >= 10 ** 6)) for r in old],
                fold_counts_in_source=False, telemetry=telemetry(rs))


def peirce():
    rs = last(rows("peirce"), "fabric", "direction", "pitch_mm")
    if not rs:
        return None
    ratio = [r["c_test_over_input"] for r in rs]
    return dict(result="reported", test="strip 25 mm, chord 41.5 deg, bending length = overhang / 2",
                strips=len(rs), c_test_over_input=dict(min=r3(min(ratio)), max=r3(max(ratio)), mean=r3(float(np.mean(ratio)))),
                elastica_reading_over_input=r3(float(np.mean([r["c_elastica_reading_over_input"] for r in rs]))),
                rows=[dict(fabric=r["fabric"], direction=r["direction"], c_input_mm=r3(r["c_input_mm"]),
                           c_test_mm=r3(r["c_test_mm"])) for r in rs])


def pads():
    rs = last(rows("pads"), "pad", "pitch_mm", "load_N", "mu_pad", "dt")
    if not rs:
        return None
    runs, ok = [], True
    for r in rs:
        # threshold bracket from the stored levels: commanded force at the slipping level, measured
        # force at the last holding level (the first formula used the force read after the strip
        # had left the pads, i.e. zero, and returned 0.5 for the loaded cases)
        eps2 = 2e-3
        held = [l for l in r["levels"] if not l["speed"] > eps2]
        slip = r["slip_at_fraction"]
        thr = None
        if slip is not None and held:
            thr = .5 * (slip * r["N_coulomb"] + min(l["N"] for l in held)) / r["N_coulomb"]
        ok = ok and thr is not None and abs(thr - 1.) <= .10
        runs.append(dict(pad=r["pad"], face_mm=r["pad_face_mm"], pitch_mm=r["pitch_mm"], load_N=r["load_N"],
                         weight_N=r3(r["weight_N"]), N_coulomb=r3(r["N_coulomb"]), last_hold_fraction=r3(r["last_hold_fraction"]),
                         slip_at_fraction=r3(slip), threshold_over_coulomb=r3(thr),
                         mu_eff=r3(.8 / thr) if thr else None, hold_slip_mm=r3(r["hold_slip_mm"]),
                         lift_slip_mm=r3(r["lift_slip_mm"]),
                         creep_while_holding_mm_per_s=r3([min(l["speed"] for l in held) * 1e3, max(l["speed"] for l in held) * 1e3]) if held else None,
                         peak_strain=r3(r["peak_strain"]), wall_per_sim=r3(r["wall_per_sim"])))
    return dict(result="pass" if ok else "fail", gate="slip threshold within 10 % of (W + load) / (2 mu), mu_pad = 0.8",
                runs=runs, telemetry=telemetry(rs))


def edge():
    rs = last(rows("edge"), "mode", "pitch_mm", "overhang_mm", "edge_radius_mm")
    if not rs:
        return None
    pin = [r for r in rs if r["mode"] == "pinned"]
    fine = [r for r in pin if abs(r["pitch_mm"] - 2.5) < 1e-9]
    ok = bool(fine) and all(r["tip_error_mm"] <= 2. for r in fine)
    return dict(result="pass" if ok else "fail", gate="tip within 2 mm of the float64 planar reference at 2.5 mm pitch (pinned, frictionless)",
                runs=[dict(mode=r["mode"], pitch_mm=r["pitch_mm"], overhang_mm=r["overhang_mm"], tip_mm=r3([r["tip_mid_x_mm"], r["tip_mid_z_mm"]]),
                           ref_tip_mm=r3([r["ref_tip_x_mm"], r["ref_tip_z_mm"]]), tip_error_mm=r3(r["tip_error_mm"]),
                           profile_rms_mm=r3(r["profile_rms_mm"]), max_lift_mm=r3(r["max_lift_mm"]),
                           ref_max_lift_mm=r3(r["ref_max_lift_mm"]), slide_mm=r3(r["slide_mm"]),
                           clamped_elastica_tip_mm=r3(r["clamped_elastica_tip_mm"]), wall_per_sim=r3(r["wall_per_sim"])) for r in rs],
                telemetry=telemetry(rs))


def build():
    from . import fabricdata
    g3_, g3p = g3()
    g6, g5 = towel()
    gates = {"G1a_cantilever": g1a(), "G1b_release_lag": g1b(), "G2_hang": g2(0.), "G2p_hang_pinched_100mm": g2(100.),
             "G3_friction_threshold": g3_, "G3p_sliding_acceleration": g3p, "G4a_strip_fold": g4a(),
             "G4b_four_layer_stack": g4b(), "G5_cost": g5, "G6_towel_half_fold": g6, "B_cusick_drape": drape(),
             "B_cantilever_test": peirce(), "C1_gripper_pads": pads(), "C2_table_edge": edge()}
    gates = {k: (v if v is not None else dict(result="open", note="not run")) for k, v in gates.items()}
    d = fabricdata.default_fabric_check()
    return dict(
        batch="fxcloth02", evaluation_class="M", simulation_only=True, fabric_measured_by_project=False,
        claim_limits=["simulation with accurate state (class M); no execution limits, no perception, no hardware",
                      "no fabric was measured by this project; published values were typed from one paper",
                      "the gripped band is an ideal kinematic grasp; nothing here shows that the robot can fold laundry"],
        solver=dict(name="ipn", module="fable/cloth/ipn.py", method="implicit Euler, Newton on the incremental potential, "
                    "block-Jacobi PCG (float64, Warp kernels), barrier contact with CCD-limited line search, lagged IPC friction",
                    dt_ms=2.0, self_contact_thickness_mm=1.0, shape_contact_thickness_mm=0.5, barrier_pressure_Pa=1e4,
                    friction_regularisation_m_per_s=1e-3, newton_tolerance_m_per_s2=.05, max_newton=30),
        test_fabric=dict(name="cotton (round-1 default)", rho=.2, bend_length_mm=22., Y=3000., nu=.3, mu_table=.4, mu_self=.5),
        round1=ROUND1, gates=gates,
        default_fabric_review=dict(
            published_bending_length_mm=r3(list(d["c_range_mm"])), published_median_mm=r3(d["c_median_mm"]),
            published_secant_stiffness_N_per_m=r3(list(d["Y_range"])), published_median_N_per_m=r3(d["Y_median"]),
            published_shear_rigidity_N_per_m=r3(list(d["shear_range"])), default_isotropic_shear_N_per_m=r3(d["default"]["shear"]),
            cotton_terry_towel_mass_g_per_m2=r3(list(d["terry_weight_range"])), default_mass_g_per_m2=200.,
            verdict="c = 22 mm and Y = 3000 N/m are inside the published range for woven apparel fabrics (not shown for towelling); "
                    "0.20 kg/m2 is half or less of a terry towel; the isotropic shear modulus is 17-70 times the measured shear rigidity"))


def table(d):
    for k, g in d["gates"].items():
        print("%-28s %-8s %s" % (k, g["result"], g.get("gate", g.get("test", g.get("note", "")))))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    d = build()
    table(d)
    if a.write:
        os.makedirs(os.path.dirname(EVIDENCE), exist_ok=True)
        with open(EVIDENCE, "w") as f:
            json.dump(d, f, indent=1, sort_keys=False)
            f.write("\n")
        print("wrote", EVIDENCE, os.path.getsize(EVIDENCE), "bytes")


if __name__ == "__main__":
    main()
