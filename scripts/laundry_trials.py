"""G3b. Whole-body coupling before reference adaptation."""
from scripts.challenges import store


def coupling():
    return dict(common=dict(model="laundry_contact",design="outboard155",cell="nominal",
                            seed=71203,compression=.00085,pitch=.025,mode="M"),
                grid=dict(task=["sock","towel","pile"],short_end=["","ab"]))


if __name__=="__main__":
    store("flexpickup",coupling())
    store("flexresume",dict(coupling(),replaces="flexpickup",retain=[0,1,2,3]))
    same=coupling()
    same["grid"]["task"]=["sock","towel"]
    store("flexplane",same)
