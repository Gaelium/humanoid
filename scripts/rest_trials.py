"""F26g. Use the original four clock/mesh combinations with a prescribed rest angle."""
from scripts import marker_test
from scripts.grasp_trials import save

ORDER=(0,1,-1)


def cases(cpu=False):
    z=list(marker_test.cases(cpu))[:4]
    for c in z:
        assert c["setting"]==3 and c["initial_state"]=="patch"
        for sign in ORDER:
            yield dict(c,rest_sign=sign,accumulation="fixed")
    if not cpu:
        for sign in ORDER:
            yield dict(z[0],rest_sign=sign,accumulation="fixed")


if __name__=="__main__":
    save("restcpu",{},list(cases(True)))
    save("restcuda",{},list(cases()))
