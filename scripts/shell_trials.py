"""Shared F21a material, new integration and mesh refinement."""
from scripts.coupons import cases
from scripts.grasp_trials import save


def common():
    return dict(model="traction",design="belt",device="cuda:0",density=.3046,modulus=1800.,
                friction=.55,stiffness=5e7,damping=.35,radius=.0015,mesh=[17,25],size=[.297,.420],
                bend=.00004,dt=1/24000,ramp_s=.5,duration=1.5)


def tests():
    return [dict(task="gravity",duration=.1)]+[p for p in cases() if p["task"]!="drape"]


if __name__=="__main__":
    save("shellpilot",common(),[tests()[k] for k in (0,1,6,7)])
    save("shellcpu",dict(common(),device="cpu"),[tests()[k] for k in (0,1,7)])
    save("shellgrid",common(),[dict(test,mesh=[n*2+1,n*3+1],dt=1/(n*3000*sub),bend=b)
          for n in (8,16) for sub in (1,2) for b in (.00004,.00064) for test in tests()])
