"""One passive R2 rounded contact geometry on the original R8 heel and drive."""
import xml.etree.ElementTree as ET

from . import cad_load


def selected(c):
    arms=c.get("short_end","")
    if not arms:
        return ""
    if (arms not in ("a","b","ab") or c.get("build_mass")!="guard" or
            "flexible" in c or "shield" in c):
        raise ValueError("Use only the rigid R2 ends with their calibrated slide moments")
    return arms


def solids(tag,key,sign,p,color):
    """One terminal semi-cylinder, a short flat and the preserved rear block."""
    stem=tag+key
    spec=f'condim="4" friction=".85 .004 .0001" rgba="{color}" mass="0"'
    return (f'<geom name="{stem}pad" type="box" pos="{p-.007} {sign*.008} 0" '
            f'size=".022 .008 .052" {spec}/>'
            f'<geom name="{stem}strip" type="box" pos="{p+.021} {sign*.002} 0" '
            f'size=".006 .002 .032" {spec}/>'
            f'<geom name="{stem}nose" type="cylinder" pos="{p+.027} {sign*.002} 0" '
            f'size=".002 .032" {spec}/>')


def inertias(xml,arms):
    import numpy as np
    from .surface_data import SLIDES
    root=ET.fromstring(xml)
    for tag in arms:
        for side,key in enumerate("lr"):
            node=root.find(f".//body[@name='{tag}{key}finger']")
            if node is None or node.find("inertial") is None:
                raise ValueError("Expected an audited slide")
            node.remove(node.find("inertial"))
            q=SLIDES[side]
            cad_load.inertia(node,(q["g"],np.array(q["mm"]),np.array(q["g_mm2"])))
    return ET.tostring(root,encoding="unicode")
