"""Late vertical contact on a two-hand placement. Wrist readings only."""
import numpy as np


class Landing:
    def __init__(self,c,p):
        self.zero=[]
        self.begin=p.path.t[p.names.index("Tare")]
        self.drop=p.path.t[p.names.index("Place")]
        self.release=p.path.t[p.names.index("Release")]
        self.next=p.path.t[p.names.index("Land")]-.5
        self.offset=0.
        self.force=0.
        self.rng=np.random.default_rng([c["seed"],337])
        self.active=c["landing"]=="wrist"
        self.log=[]
        self.count=0

    def apply(self,t,poses,readings):
        if t<self.begin+.15 or t>=self.release+.6:
            return
        if t+1.e-8<self.drop:
            self.zero.append(sum(readings))
            return
        if t+1.e-8>=self.next and t<self.release:
            obs=np.mean(self.zero)-sum(readings)+self.rng.normal(0.,.21)
            self.force+=.30*(round(obs*10.)*.1-self.force)
            if self.active:
                rate=np.clip(.0004*(self.force-3.),-.0018,.004)
                self.offset=float(np.clip(self.offset+rate*.01,-.00175,.0025))
            if self.count%5==0:
                self.log.append((t,self.force,self.offset*1000.))
            self.next+=.01
            self.count+=1
        poses[:,2]+=self.offset*min(1.,(self.release+.6-t)/.60)
