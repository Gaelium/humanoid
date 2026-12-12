"""Keep a narrow fabric contact and the full handle patch on one permanent pad."""
from scripts.palm_relief import outboard,store
from scripts.spread_trials import settings,inputs
from scripts.jaw_rate import initial,config,save


def rigid(short):
    s=outboard()
    s["grid"]["center_guides"]=s["grid"]["center_guides"][:1]
    if short:
        s["common"]["shoe_span"]=.044
    else:
        s["common"]["shoe"]="stepped"
    return s


def arch(short):
    return dict(gripper="round",shoe_span=.044) if short else dict(gripper="stepped")


def spread(gaps):
    return [dict(row|arch(short),half_span=span) for span in gaps for row in list(inputs())[2::6]
            for short in ([False,True] if span!=.078 else [False])]


if __name__=="__main__":
    store("shortarm",rigid(True))
    store("steparm",rigid(False))
    save("stepspread",settings(),spread([.078]))
    save("stepfold",config(),[initial()|arch(short) for short in (True,False)])
    save("steprange",settings(),spread([.087,.096]))
