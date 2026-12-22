"""Build blank owner records only. The offline writer has no capture or device interfaces."""
import csv
import io
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/".local/cxreal/owner01"

K3 = (
    ("height","Counter height","Floor to work surface at the front"),
    ("depth","Counter depth","Back wall to front edge, perpendicular"),
    ("clearance","Upper clearance","Work surface to lowest overhead obstruction"),
    ("projection","Cabinet projection","Back wall to front of overhead obstruction"),
    ("return_left","Left return","Wall to end of side panel, facing counter"),
    ("return_right","Right return","Same datum at right, include end panels"),
    ("bay","Open bay width","Narrowest gap between side returns"),
    ("turn_width","Turning width","Clear floor, parallel to counter"),
    ("turn_depth","Turning depth","Front edge line to nearest obstacle"),
    ("shelf","Shelf height","Floor to accessible shelf surface"),
    ("shelf_depth","Shelf setback","Counter front line to intended set-down"),
    ("rim","Basin rim","Work surface to rim, positive above"),
    ("basin","Basin depth","Rim to bottom at same station"),
    ("basin_setback","Basin setback","Counter front edge to near basin rim"),
)
K5 = ("Fabric, orientation and support","Finger side and covered zones","Tip, seam and heel coverage",
      "Known total thickness, mm","Acquisition and layers caught","Lift height range, mm",
      "Slip relative to jaw, mm","Slip onset or loss observed","Any known force or dwell",
      "Release, sticking and residue","Visible marks or damage","Number of attempts if known")
K1 = ("Board at 0.5 m","Board at 1.0 m","Board at 1.5 m","Board at 2.0 m","Box of known height",
      "Towel","Light shirt","Dark shirt","Mug and handle","Plate and rim","Spoon","Glass",
      "Doorway","Open cupboard")
K2 = ("Dry mass, g","Flat length and width, mm","1 layer, mm","2 layers, mm","4 layers, mm",
      "Overhang length, mm","Free edge drop, mm","Slide on counter finish, degrees",
      "Slide on same fabric, degrees","Two supports, spacing in mm","Scale and outline file ID",
      "Half-fold stack height, mm","Hem, weave, face and direction")
K4 = ("Tool subtype and head footprint","Total and supported mass, kg","Handle section, usable span, grip sites",
      "Pinch points, clearance and padding","Neck stops, hinge axes and swivel","Wheel size and balance from neck",
      "Hose or cord routing and tension","Switch location and travel","Pad type, replacement and disposal",
      "Flex, flip angle or restoring torque","Floor, heading, use angle and load","Breakaway, running and reverse force",
      "Steering and threshold profile","Parked pose, jaw access and return")


def csv_data(columns, rows):
    out = io.StringIO(newline="")
    f = csv.writer(out)
    f.writerow(columns)
    f.writerows(rows)
    return out.getvalue()


def blanks():
    ids = ["session_id","setup_id","specimen_id","split"]
    parts = {"K3.csv":csv_data(["id","quantity","datum","first_mm","second_mm","uncertainty_mm","notes"],
                                ([k,title,datum,"","","",""] for k,title,datum in K3))}
    for key,fields,cols in (("K5",K5,["bare","covered"]),("K2",K2,["first","second","uncertainty"]),
                            ("K4",K4,["vacuum","swiffer"])):
        parts[key+".csv"] = csv_data(ids+["field"]+cols+["notes"],
                                    ([""]*4+[field]+[""]*(len(cols)+1) for field in fields))
    fields = ids+["scene","light","frame","time_ns","resolution","exposure","sdk_version","depth_mode",
                  "settings","raw_left","raw_right","sdk_depth","validity","factory","active_raw","active_rect",
                  "datum","range_mm","pose","axis_deg","handle_deg","grip_mm","reference","uncertainty",
                  "approach_clear","mask","notes"]
    parts["K1.csv"] = csv_data(fields,([""]*4+[s,l,i]+[""]*(len(fields)-7) for s in K1
                               for l in ("day","evening") for i in range(1,11)))
    parts["groups.csv"] = csv_data(ids+["study","notes"],[])
    return parts


def printable():
    from reportlab.pdfgen.canvas import Canvas
    from reportlab.lib.utils import simpleSplit
    from reportlab.lib.colors import HexColor
    buffer = io.BytesIO()
    c = Canvas(buffer,pagesize=(612,792),invariant=1)
    c.setTitle("Household robot   /   Private observation sheets")
    dark = HexColor("#172d3f")
    accent = HexColor("#126453")
    light = HexColor("#e8f3ef")
    border = HexColor("#a8b9bf")
    page = 0

    def line(x,y,s,size=10,bold=False,ink=dark,limit=531):
        font = "Helvetica-Bold" if bold else "Helvetica"
        if c.stringWidth(s,font,size) > limit:
            raise ValueError(s)
        c.setFillColor(ink)
        c.setFont(font,size)
        c.drawString(x,y,s)

    def prose(y,s):
        for row in simpleSplit(s,"Helvetica",10,527):
            line(41,y,row)
            y -= 14
        return y-6

    def begin(tag,title,intro):
        nonlocal page
        page += 1
        line(40,747,"CODEX  /  FABLE     +     HOUSEHOLD ROBOT",9,True,accent)
        line(468,747,tag,9,True,accent,102)
        line(40,711,title,23,True)
        y = prose(686,intro)
        line(40,y-8,"Local session ID  __________________     Setup  __________________     Date  __________________",10)
        return y-26

    def grid(y,headers,widths,rows,h=29):
        if sum(widths)!=532:
            raise ValueError(widths)
        for i,row in enumerate([headers,*rows]):
            height = 23 if i==0 else h
            x = 40
            for text,w in zip(row,widths,strict=True):
                c.setStrokeColor(border)
                c.setLineWidth(.5)
                c.setFillColor(light if i==0 else HexColor("#ffffff"))
                c.rect(x,y-height,w,height,fill=1,stroke=1)
                line(x+5,y-height/2-3,text,8.6,i==0,accent if i==0 else dark,w-10)
                x += w
            y -= height
        return y-17

    def finish(y,notes):
        for note in notes:
            y = prose(y,note)
        if y < 42:
            raise ValueError(("page overflow",page,y))
        c.setStrokeColor(border)
        c.line(40,47,572,47)
        line(40,29,"PRIVATE    /    Keep completed records in private/cxreal/ only. Leave unknowns blank.",8,True,accent)
        line(527,29,f"{page}  /  6",9,True,accent)
        c.showPage()

    y = begin("K3   /   FIRST","Where can the robot approach?",
        "Start with the first four rows and floor turning space. Measure twice at the same place from the same datum. Use millimetres. Record instrument uncertainty separately. One location is enough.")
    y = grid(y,("Measure","From and to","First","Again","+/-"),[105,235,66,66,60],
             [(a,b,"","","") for _,a,b in K3],28)
    finish(y,["If a panel is absent, write absent. A blank means unknown. Describe protruding trim or a faucet only if it affects the clear path. Skip inaccessible surfaces.",
              "Same station, tape resolution and any obstructions   ______________________________________",
              "These readings test whether moving the base can clear the cabinets before we change arm reach."])

    y = begin("K5   /   NEXT","What did each finger surface do?",
        "Use memories or notes from the original observations only. One sheet per fabric. No further lifts, force tests or loading of the loose prototype. Leave unmeasured quantities blank.")
    y = grid(y,("Existing observations","Bare PLA","Local covering"),[192,170,170],
             [(v,"","") for v in K5],32)
    finish(y,["Lift height is the vertical distance above support. Slip is how far one fabric landmark moved relative to the finger. An observation of sliding gives no displacement unless it was measured.",
              "A seam near the shoulder could catch on release. The highest-value detail is where the tape stopped relative to the tip, strip and heel. A sketch is welcome in the space below."])

    y = begin("K1   /   SESSION","Can the camera resolve a grasp?",
        "For an owner-managed ZED Mini session on a tripod, keep the geometry and settings that were active during capture. Avoid faces, identifiers and personal items. No camera connection is needed to fill this sheet.")
    fields = ("Object or specimen ID and split","Resolution, exposure, frame rate","SDK version, depth mode and settings",
              "Factory file ID","Active raw calibration file ID","Active rectified calibration file ID",
              "Raw left and right image IDs","SDK depth, units and validity file IDs","Time base and sync check",
              "Left lens datum, orientation and range","Reference shape, dimensions and error","Target pose and axis, handle direction",
              "Grasp width and approach label","Material masks and edge references")
    y = grid(y,("Session record","Value or local file ID"),[209,323],[(v,"") for v in fields],27)
    finish(y,["Use independent measurements for the reference geometry. An unknown approach remains unlabeled. Keep stereo raw pairs, depth and validity synchronized. Save calibration for each session.",
              "Before fitting, group by setup, capture session and specimen. Keep linked records together. Use fit, validation or final. An incomplete split is a pilot. Leave final data sealed."])

    y = begin("K1   /   SCENES","Which surfaces lose depth?",
        "Use this as a checklist for the same physical setup. Record ten synchronized frames per lighting condition where available. Index each frame in K1.csv. Repeat with independent placements or sessions.")
    y = grid(y,("Target","Day /10","Evening /10","Datum, measured range and error, mm"),
             [132,72,76,252],[(v,"","","") for v in K1],28)
    finish(y,["Record matte and reflective regions separately. A glass surface without a trustworthy reference can still give a missing-depth count, but cannot establish accuracy.",
              "Keep all frames of a setup together. Record placement, specimen and orientation changes privately."])

    y = begin("K2   /   FABRIC","How does the cloth bend and slide?",
        "Use separate sheets for towel, shirt and sock. Include a scale in the plane of the fabric. Use the same dry specimen, face, direction and section throughout. Skip unavailable or unsuitable readings.")
    y = grid(y,("Quantity","First","Again","Error or notes"),[192,91,91,158],
             [(v,"","","") for v in K2],25)
    finish(y,["Thickness   Use the same flat 50 x 50 mm contact area and 100 g total resting mass for 10 s. Record actual mass, area and thickness after subtracting the fixture. Mark seams or smaller areas.",
              "Overhang   Advance past a level edge in 5 mm increments. After 10 s at each mark, note the first unsupported length giving 20 mm central drop. Keep the prior mark and a scaled side view. No stretching.",
              "Slide and hang   Record the angle of first sustained movement on each named surface if known. Include a scaled front view with two support points, support spacing and direction. Leave other fields blank."])

    y = begin("K4   /   LATER","Will the same hands fit both tools?",
        "Use existing measurements only. Describe the actual vacuum type and Swiffer head. Skip unknown fields. No powered operation, force trial, tool modification or purchase is requested.")
    y = grid(y,("Tool and floor observations","Vacuum","Swiffer"),[207,162,163],
             [(v,"","") for v in K4],28)
    finish(y,["Use mm, degrees, N and N m unless shown otherwise. Distinguish supported mass from total mass. Record grip spacing, floor condition, loading direction and head angle where known.",
              "For existing force series keep five repeats and both directions separate. Record the original source, uncertainty and any snag or loss of control. Leave powered behavior untested."])
    c.save()
    return buffer.getvalue()


def build():
    if OUT.resolve()!=OUT or OUT.exists():
        raise ValueError("Use a new local kit directory")
    files = {name:text.encode() for name,text in blanks().items()}
    files["sheets.pdf"] = printable()
    files["READ_ME.txt"] = ("Start with K3 and existing K5 observations. No repeat lifts.\n"
        "Use opaque IDs. Copy blanks into private/cxreal/ before adding data.\n"
        "Keep individual measurements, calibration and images off Git and out of shared reports.\n"
        "For fitting, put group assignments in groups.csv before analyzing images.\n"
        "Use split values fit, validation, final or pilot. Real repeats stay together.\n").encode()
    OUT.mkdir(mode=0o700,parents=True)
    with ZipFile(OUT/"owner-kit.zip","x",compression=ZIP_DEFLATED) as z:
        for name,data in files.items():
            z.writestr(name,data)
            (OUT/name).write_bytes(data)


if __name__=="__main__":
    build()
