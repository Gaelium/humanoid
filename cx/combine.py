"""Scoped assembly of independently selectable sensing, planning and housing choices."""
from contextlib import contextmanager
import time
from unittest.mock import patch
import xml.etree.ElementTree as ET

from .co_run import require,sha


def robot(xml):
    """Hash the single-post robot separately from the scene, independent of XML whitespace."""
    doc = ET.fromstring(xml)
    base, = doc.findall("./worldbody/body[@name='base']")
    require(len(base.findall(".//geom[@name='depth_unit']"))==1 and
            not base.findall(".//geom[@name='depth_unit_l']"),"Expected one right camera")
    return sha(ET.canonicalize(ET.tostring(base,encoding="unicode"),strip_text=True).encode())


def inspect(case,world):
    from fable import hardware
    from fable.world import settings,stub_plan
    from robot import home
    from robot.ledger import canonical
    b,m,v,xml,_ = hardware.build(settings(case,world),stub_plan())
    require(b.dt==.00025 and b.d.rate==200 and case["camera_mount"]=="right")
    return dict(assets=sha(xml.encode()),machine=robot(xml),initial=home.state_hash(v),
                scene=sha(canonical(world).encode()),seed=case["seed"]),m,v


def direct(task,camera,image):
    from cxsense import optics,rim
    require(task=="mug")
    frame = optics.Frame(camera,image)
    evidence = {}
    estimated = rim.body(frame,evidence,gated=False)
    return rim.direct(frame,estimated,evidence),evidence


@contextmanager
def plans(machine,*,fast):
    """Wrap the planner boundary. No scene or scorer data enter the factory."""
    from fable import g7,skills
    from cxsense import transfer_checks
    from robot.ledger import canonical
    from . import motion
    base = g7.skill_for
    history = []
    def create(case,room,options):
        require(set(case)<={"task","camera_mount","mode","seed","design","load_audit","dt","variant"}
                and case["mode"]=="M" and case["seed"]==0 and case["camera_mount"]=="right"
                and case["task"]==room["item"],"Planner information mismatch")
        incoming = sha(canonical(g7.plain(room)).encode())
        start,cpu = time.perf_counter(),time.process_time()
        skill = base(case,room,options)
        require(type(skill) is skills.PickPlace and not skill.w.tied)
        if fast:
            motion.accelerate(skill)
        native = skill.plan
        def run():
            answer = native()
            log = dict(cpu_s=time.process_time()-cpu,wall_s=time.perf_counter()-start,
                       input_sha256=incoming,brief=case.copy(),candidates=skill.summary().get("tried",0),
                       machine=robot(skill.w.xml),calls=int(skill.p.calls),physical=int(skill.w.checks),
                       cache=dict(getattr(getattr(skill,"static_checks",None),"stats",{})))
            cache = log["cache"]
            require(log["calls"]==log["physical"]+cache.get("point_hits",0)+cache.get("checks_reused_in_lines",0))
            require(log["machine"]==machine,"Planning and physical robot declarations disagree")
            if answer is not None:
                require(getattr(answer,"feedback",None) is None)
                raw = transfer_checks.command(answer,dict(brief=case,machine=machine))
                log.update(command=sha(raw.encode()),duration=answer.duration,force_N=answer.effort,
                           gap_m=answer.gap,screen_mm=1000.*answer.screen)
            history.append(log)
            return answer
        skill.plan = run
        return skill
    with patch.object(g7,"skill_for",create):
        yield history


def record_time(result,function,*args,**kwargs):
    start,cpu = time.perf_counter(),time.process_time()
    value = function(*args,**kwargs)
    result.update(wall_s=time.perf_counter()-start,cpu_s=time.process_time()-cpu)
    return value
