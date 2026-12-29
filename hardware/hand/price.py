"""What one broad and one slim hand cost in the US: python -m hardware.hand.price

Reads parts.csv. Only the class "listing" counts as confirmed: a public price page opened on that date. It is not a quotation, and
nothing has been bought. Tax and duty stand apart; both rates are package 6's (bodies/data/rates.json of 23 December 2026). Printing,
assembly, postage, the scale that tests coupon_wrist and the countersink bit are not in it, nor is the wrist: it is a concept (wristcad.py), and its rows, groups "unit" and "yoke", make sums of their own.
python -m bodies.cost reads parts.csv by itself since 28 December 2026, the wrist too, and says what the whole robot costs. The line "for package 6" (goods with the
duty on the new parts, without the PETG that package 6 has in its own line) is what it was given before that, without the wrist.
"""
import csv
from pathlib import Path

SALES_TAX = .08             # assumed, the state is not known
DUTY = .419, .169, .494     # on goods from China: in force, low end, high end
CONCEPT = "unit", "yoke"    # rows of the wrist, for two of them, in no sum of the hands


def rows():
    with open(Path(__file__).with_name("parts.csv"), newline="") as f:
        return [dict(r, usd=round(float(r["buy_pair"]) * float(r["unit_usd"]), 2)) for r in csv.DictReader(f)]


def total(cell=False):
    """USD for the pair. ``cell``: with a load cell and its converter in each wrist."""
    return sums([r for r in rows() if r["group"] not in ("test", *CONCEPT) and (cell or r["group"] != "cell")])


def sums(use):
    goods = sum(r["usd"] for r in use)
    china = sum(r["usd"] for r in use if r["china"] == "1")
    filament = sum(r["usd"] for r in use if r["id"] == "petg")
    out = dict(goods=goods, confirmed=sum(r["usd"] for r in use if r["class"] == "listing"), sales_tax=SALES_TAX * goods,
               duty=DUTY[0] * china, duty_low=DUTY[1] * china, duty_high=DUTY[2] * china)
    out["all"] = goods + out["sales_tax"] + out["duty"]
    out["for package 6"] = goods - filament + out["duty"]
    return {k: round(v, 2) for k, v in out.items()}


def main():
    for r in rows():
        print(f"{r['id']:11} {r['buy_pair']:>2} x {r['unit_usd']:>5} = {r['usd']:6.2f}  {'confirmed' if r['class'] == 'listing' else r['class']:13} "
              f"{r['checked'] or '-':10}  {r['component']}  {r['source']}")
    unit, yoke = (sums([r for r in rows() if r["group"] == g]) for g in CONCEPT)
    for name, x in (("pair without wrist force", total()), ("pair with a load cell for each wrist", total(cell=True)), ("CONCEPT, not in these: two sensor units without their cells, mostly estimates", unit),
                    ("CONCEPT, not in these: yoke, gears, belt and yaw joint of two wrists without servos, mostly estimates", yoke)):
        print(f"{name}: " + ", ".join(f"{k} {v}" for k, v in x.items() if x not in (unit, yoke) or k != "for package 6"))


if __name__ == "__main__":
    main()
