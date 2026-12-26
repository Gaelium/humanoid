"""What one broad and one slim hand cost in the US: python -m hardware.hand.price

Reads parts.csv. Only the class "listing" counts as confirmed: a public price page opened on that date. It is not a quotation, and
nothing has been bought. Tax and duty stand apart; both rates are package 6's (bodies/data/rates.json of 23 December 2026). Printing,
assembly, postage, the scale that tests coupon_wrist and the countersink bit are not in it. For python -m bodies.cost --hand-usd take the line
"for package 6": goods with the duty on the new parts, without the PETG that package 6 has in its own line.
"""
import csv
from pathlib import Path

SALES_TAX = .08             # assumed, the state is not known
DUTY = .419, .169, .494     # on goods from China: in force, low end, high end


def rows():
    with open(Path(__file__).with_name("parts.csv"), newline="") as f:
        return [dict(r, usd=round(float(r["buy_pair"]) * float(r["unit_usd"]), 2)) for r in csv.DictReader(f)]


def total(cell=False):
    """USD for the pair. ``cell``: with a load cell and its converter in each wrist."""
    use = [r for r in rows() if r["group"] != "test" and (cell or r["group"] != "cell")]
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
    for name, cell in (("pair without wrist force", False), ("pair with a load cell in each wrist", True)):
        print(f"{name}: " + ", ".join(f"{k} {v}" for k, v in total(cell).items()))


if __name__ == "__main__":
    main()
