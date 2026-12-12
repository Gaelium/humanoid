"""Retain the small-search control and rank only settings with adequate coverage."""
from scripts.marker_shell import moving,develop,save


if __name__=="__main__":
    settings=dict(moving(),skin=.0045)
    save("hangbase",moving(),develop()[:1])
    save("hangwide",settings,develop())
    save("hangproof",dict(settings,device="cpu"),develop()[:1])
