"""F27b development starts, without a hand in the scene."""
from scripts.loose_drop import settings,save


def starts():
    return [dict(seed=55010+i,incline=a,flip=i%2==1,overlap=b,bend=d)
            for i,a in enumerate((0.,0.,12.,-20.)) for b in (.025,.050) for d in (.00004,.00001)]


if __name__=="__main__":
    save("benddrop",settings(),starts())
