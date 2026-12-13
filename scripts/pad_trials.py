"""F39i–j. Pad measurement limits before considering any actuator electronics."""
from itertools import product
from robot.pad_bridge import RANGES,SERVICES,REJECTION
from robot.load_stop import SPEEDS,LAGS,LEVELS
from scripts.spring_variants import cases
from scripts.challenges import store


def sensors():
    for kg,step,ratio,service,cross in product(RANGES,(False,True),(0.,.78),SERVICES,REJECTION):
        yield dict(model="pad_bridge",task="grip",design="packed155",seed=0,mode="M",
                   kg=kg,step=step,ratio=ratio,service=service,cross=cross)


def stops():
    base=cases()[14]
    for kg,load,speed,delay in product((0,*RANGES),LEVELS,SPEEDS,LAGS):
        yield dict(base,model="load_stop",kg=kg,load_N=load,rate_mm_s=speed,lag_ms=delay)


if __name__=="__main__":
    store("padbridge",dict(common={},cases=list(sensors())))
    store("loadstop",dict(common={},cases=list(stops())))
