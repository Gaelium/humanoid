"""F40l. Passive three-coordinate response of both shoes, before integration."""
from itertools import product
from robot.seat_flex import CLOCKS,CASES
from scripts.challenges import store


def cases():
    for side,key,zeta,(x,z,force),hz in product((0,1),("land","holes"),(.05,.20),CASES,CLOCKS):
        yield dict(model="seat_flex",task="seat",design="packed155",mode="M",seed=0,
                   side=side,support=key,zeta=zeta,x_mm=x,z_mm=z,N=force,hz=hz,
                   start_label="Passive loaded shoe / known wrench / no arm")


if __name__=="__main__":
    rows=list(cases())
    assert len(rows)==96
    store("seatload",dict(common={},cases=rows))
