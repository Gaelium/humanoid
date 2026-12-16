"""NVIDIA EGL replay of the complete scored cxcloth15 fabric and machine trajectories."""
import sys

from . import transfer, transfer_table as table


def title(name,row):
    cell = row["cell"]
    shape = cell["pattern"]
    if (name not in table.ORDER or cell["cell"]!=name or row["phase"]!="full"
            or row["outcome"] not in ("pass","fail") or
            (row["outcome"]=="pass")!= (not row["events"])):
        raise ValueError("No scored full trajectory")
    return (f'{name[:-1].title()} sock  /  {shape["length_mm"]} × {shape["width_mm"]} mm'
            f'  /  {shape["mass_g"]} g')


def main():
    transfer.worker.require_guard()
    name, = sys.argv[1:]
    if name not in table.ORDER:
        raise ValueError("Unregistered garment")
    # Keep the entire paired panel and the local film inputs bound to the same evidence.
    panel = table.panel("full")
    scored = panel["rows"][name]
    with transfer.configured():
        from . import coupled_view
        scene = transfer.frames.scene(name,"full")
        if (scene.report_sha256!=scored["full"]["sha256"]
                or scene.record["outcome"]!=scored["outcome"]):
            raise ValueError("Different public result")
        # Change only the display label on the reconstructed scene.
        scene.a.c = dict(scene.a.c,tool=title(name,scene.record))
        coupled_view.render(scene,False)


if __name__=="__main__":
    main()
