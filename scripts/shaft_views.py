"""F36b retained motion repeat set, including two different outcomes at one site."""
from scripts.grasp_trials import save
from scripts.inspect_grips import entries,copies

SELECTION=(4,16,37,38,40)


if __name__=="__main__":
    rows=entries("rackpick")
    save("rackfilm",{},copies([rows[i] for i in SELECTION]))
