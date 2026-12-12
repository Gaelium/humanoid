"""F24a. From empty hands to the first unassisted released fold."""
from scripts.grasp_trials import save
from scripts.grip_shells import setup


def fold_settings():
    return dict(setup(),task="half",model="fold_free",refit=5,start_label="Guided hands / bare table / no fixture")


def stock(large):
    if large:
        return dict(size=[.36,.48],mesh=[37,49],travel=5.4)
    return dict(size=[.24,.32],mesh=[25,33],travel=3.6)


def motions():
    return [dict(stock(large),inset=inset,gripper=g) for large in (False,True)
            for inset in (.001,.032) for g in ("broad","fixed","roller")]


if __name__=="__main__":
    save("halfpilot",fold_settings(),[motions()[0],motions()[2]])
    save("barehalf",fold_settings(),motions())
    save("barecpu",dict(fold_settings(),device="cpu"),[motions()[0]])
