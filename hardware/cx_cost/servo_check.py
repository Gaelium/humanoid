"""Order-level wrist alternatives and an asynchronous sensor-age sensitivity. No I/O to devices."""
from decimal import Decimal as D
import json
import math
import sys

from . import audit, reassess, rollup

LABELS = ("fable_allowance","mixed","original_bulk","all_c047")
DATE = "2026-12-16"


def quote(goods,freight,replace,new):
    billed = audit.delivered(goods,freight)
    changed = audit.delivered(goods-replace+new,freight)
    return dict(subtotal=new,dry_before_extra_checkout_charges=changed["total"],
                delta=changed["total"]-billed["total"],
                strict_extra_headroom=audit.TARGET-changed["total"]-D(".01"))


def timing():
    from robot.bus_time import plan, wire_time
    three = plan("three",.00025)
    stress = plan("stress",.00025)
    wrist = [three.apply-i*three.slot for i in range(6)]
    slow = [stress.apply-i*stress.slot for i in range(6)]
    joint = [three.jaw(k)[1]-three.jaw(k)[0] for k in "ab"]
    periods = []
    for age,latch in ((0,0),(1000,0),(1000,1000)):
        values = [v+age+latch for v in wrist]
        periods.append(dict(sensor_assumption_us=age,duty_assumption_us=latch,
                            wrist_us=values,later_than_stress=sum(v>w for v,w in zip(values,slow)),
                            jaw_us=[t+age+latch for t in joint]))
    return dict(stress_wrist_us=slow,assumptions=periods,
                wrist_read_slack_us=three.slot-wire_time(1,4)["read_us"],
                wrist_write_slack_us=three.apply-6*three.slot-wire_time(6,4)["write_us"],
                jaw_read_slack_us=250-wire_time(1,2)["read_us"],
                jaw_write_slack_us=three.jaw_lag-500-wire_time(2,2)["write_us"],
                motor_counts_at_half_degree=round(4096/720,3),
                arc_mm_per_100mm_at_full_play={k:round(100*math.radians(.5)*teeth/44,4)
                                               for k,teeth in zip(("yaw","pitch","roll"),(36,20,34))})


def report():
    costs = reassess.report()
    routes = rollup.summary()["inboard"]
    stock = reassess.unique(audit.read("review_sources.csv"),"key")
    cheap,domestic = (D(stock[k]["usd"]) for k in ("servo","domestic"))
    ref = reassess.unique(audit.read("reference.csv"),"id")["c01"]
    if int(ref["B"])!=14 or D(ref["checkpoint_usd"])!=D("20.63") or (cheap,domestic)!=(22,D("28.34")):
        raise ValueError("Recheck supply alternatives")
    orders = dict(zip(LABELS,(14*D(ref["expected"]),12*cheap+2*domestic,
                              14*D(ref["checkpoint_usd"]),14*cheap),strict=True))
    options = {}
    for case,route in routes.items():
        items = {r["id"]:r for r in costs["items"] if r["case"]==case}
        remove = [r for r in items.values() if r["ref"]=="c01"]
        line = sum(r["usd"] for r in remove)
        if ({r["id"]:r["buy"] for r in remove}!={"wrist":12,"wrist_extra":2}
                or line!=orders["mixed" if case=="economical" else "fable_allowance"]
                or any(x["ref"]=="c01" for x in route["changes_before_freight"])):
            raise ValueError("Ambiguous original wrist quantities")
        for finish in (False,True):
            goods = sum(route["goods_evidence"].values())-(items["finish_hand"]["usd"] if finish else 0)
            shipping = route["dry"]["freight"]
            base = route["with_owner_finishing"] if finish else route["dry"]["total"]
            if audit.delivered(goods,shipping)["total"]!=base:
                raise ArithmeticError("Lost original scope")
            options[case+("_owner_finish" if finish else "")] = dict(
                reference=base,removed_goods=line,existing_motor_freight=items["motor_freight"]["usd"],
                options={k:quote(goods,shipping,line,order) for k,order in orders.items()})
    return dict(as_of=DATE,inboard_conditional=options,serial=timing(),
                checkout_freight_delta=None,uncovered_servo_duty=None,
                verified_installation=False,revised_expected_cost=None)


if __name__=="__main__":
    if sys.argv[1:]==["guard"]:
        from cx import cool
        cool.MODULES += ("hardware.cx_cost.servo_check",)
        sys.argv[1:] = ["--light","hardware.cx_cost.servo_check"]
        cool.main()
    elif not sys.argv[1:]:
        print(json.dumps(report(),default=str,sort_keys=True,indent=2))
    else:
        raise ValueError("Use guard for local evaluation")
