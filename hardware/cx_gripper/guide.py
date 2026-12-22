"""Illustrated, actual-size reference sheets for the gravity-seated fit comparator."""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BASE = ROOT/".local/fit/cxgrip01"
W,H,X = 215.9,279.4,107.95
INK,NAVY,MUTE = "#142D3A","#194562","#475F68"
SEA,PALE,TINT = "#006762","#D3EBE6","#F0F6F7"
SPICE,HONEY,LINE = "#91411D","#FFD19A","#A5BCC3"
WHITE = "#FFFFFF"


def check(x):
    if not x:
        raise ValueError("Drawing and checked solid specifications differ")


class Guide:
    def __init__(self,proof,output):
        from reportlab.pdfbase import pdfmetrics
        from reportlab.pdfbase.ttfonts import TTFont
        from reportlab.pdfgen.canvas import Canvas
        from reportlab.lib.units import mm
        self.proof,self.mm = proof,mm
        fonts = Path("/usr/share/fonts/truetype/lato")
        for name,style in (("R","Regular"),("B","Bold"),("H","Heavy")):
            pdfmetrics.registerFont(TTFont(name,str(fonts/("Lato-"+style+".ttf"))))
        self.c = Canvas(output,pagesize=(W*mm,H*mm),invariant=1,pageCompression=1)
        self.c.setTitle("Passive gripper  /  Fit drawings and measurement sheets")
        self.c.setAuthor("Codex household robot  /  cxgrip01")
        self.c.setSubject("Unpowered geometry only. Actual-size reference in millimetres.")
        self.pdfmetrics = pdfmetrics

    def txt(self,x,y,s,size=10,font="R",col=INK,al="left",width=None):
        pts = size/self.mm
        w = self.pdfmetrics.stringWidth(s,font,pts)
        start = x-{"left":0.,"mid":.5,"end":1.}[al]*w
        if start < 8. or start+w > W-8. or (width and w > width):
            raise ValueError(f"Text runs beyond column ({w:.1f} mm) {s}")
        self.c.setFillColor(col)
        self.c.setFont(font,pts)
        self.c.drawString(start,y,s)

    def lines(self,x,y,strings,width,size=10,leading=5,col=MUTE):
        for i,s in enumerate(strings):
            self.txt(x,y-leading*i,s,size,col=col,width=width)

    def rect(self,x,y,w,h,fill=TINT,edge=None):
        if edge:
            self.c.setLineWidth(.27)
            self.c.setStrokeColor(edge)
        if fill:
            self.c.setFillColor(fill)
        self.c.rect(x,y,w,h,stroke=int(edge is not None),fill=int(fill is not None))

    def line(self,x,y,a,b,col=MUTE,thick=.28,dash=None):
        self.c.saveState()
        if dash:
            self.c.setDash(dash)
        self.c.setLineWidth(thick)
        self.c.setStrokeColor(col)
        self.c.line(x,y,a,b)
        self.c.restoreState()

    def dot(self,x,y,r=1.1,col=SEA):
        self.c.setFillColor(col)
        self.c.circle(x,y,r,fill=1,stroke=0)

    def dimension(self,x1,x2,y,label,col=NAVY):
        self.line(x1,y,x2,y,col)
        for x in (x1,x2):
            self.line(x-1,y-1,x+1,y+1,col,.42)
            self.line(x,y-2.5,x,y+2.5,col,.2)
        self.txt((x1+x2)/2,y+1.8,label,9,"B",col,"mid",x2-x1+7)

    def head(self,n,topic,title,sub):
        self.c.scale(self.mm,self.mm)
        self.rect(15,262,7,3,SEA)
        self.txt(25,262,"CXGRIP  /  01     •     "+topic.upper(),9,"H",SEA)
        self.txt(W-15,262,f"PASSIVE FIT     /     {n:02d}    OF    04",9,"B",MUTE,"end")
        self.txt(15,249,title,24,"H",width=185)
        self.txt(15,241,sub,10.5,col=MUTE,width=185)
        self.line(15,235,W-15,235,LINE)

    def foot(self):
        self.line(15,22,W-15,22,LINE)
        self.txt(15,15,"Actual size on US Letter   /   100%   /   No scaling",8.5,"B",MUTE,width=80)
        self.line(100,16.1,200,16.1,INK,.47)
        for i in range(11):
            self.line(100+10*i,16.1,100+10*i,18.8 if i%5 == 0 else 17.5,INK)
        self.txt(150,18.3,"Verify this line measures 100 mm",7.6,"B",MUTE,"mid")
        self.c.showPage()

    def jaw(self,x,y,sign):
        c = self.c
        c.saveState()
        c.translate(x,y)
        c.scale(sign,1)
        c.setStrokeColor(SEA)
        c.setFillColor(PALE)
        c.setLineWidth(.35)
        p = c.beginPath()
        p.moveTo(.8,0)
        for a,b in ((26,0),(26,23),(16,23),(16,70),(4,70),(4,82)):
            p.lineTo(a,b)
        p.curveTo(4,83.105,3.105,84,2,84)
        p.curveTo(.895,84,0,83.105,0,82)
        for a,b in ((0,26),(.8,25.2),(.8,0)):
            p.lineTo(a,b)
        p.close()
        c.drawPath(p,stroke=1,fill=1)
        self.line(0,26,0,82,SEA,.85)
        self.line(1,14,25.8,14,SEA,.22,(1,1))
        c.restoreState()

    def assembly(self):
        self.head(1,"Assembly","Two slides, one common guide",
                  "Section through the middle of the 36 mm setup. Both jaws lift out. All dimensions are in mm.")
        x,y = X,125
        self.rect(x-82,y-3.2,164,3.2,NAVY,INK)
        self.line(x,y-9,x,y+91,LINE,.25,(2,1))
        for s in (-1,1):
            self.rect(x+(78 if s>0 else -82),y,4,11,NAVY,INK)
            self.rect(x+(44 if s>0 else -78),y,34,23,HONEY,SPICE)
            self.txt(x+s*61,y+12,"34",11,"H",SPICE,"mid")
            self.txt(x+s*61,y+6,"SPACER",8,"H",SPICE,"mid")
            self.jaw(x+s*18,y,s)
            self.line(x+s*18,y+84,x+s*18,y+98,MUTE,.2)
        self.dimension(x-18,x+18,y+95,"36 opening")
        self.dimension(x-82,x+82,y-12,"164 tray")
        self.lines(30,201,["Heel thickness 16","Toe thickness 4","Tip radius 2"],42,9.6)
        self.line(61,201,x-22,201,SEA)
        self.dot(x-22,201,.77)
        self.lines(152,189,["Working section","58 above the root"],44,9.6)
        self.line(151,190,x+29,190,SEA)
        self.dot(x+29,190,.77)
        self.lines(28,166,["Outer tab","faces the stop"],37,9.6)
        self.line(50,160,x-39,144,SEA)
        self.dot(x-39,144,.77)
        self.lines(162,163,["Level guide","Gravity only"],41,9.6)
        self.line(184,157,x+80,132,NAVY)
        self.dot(x+80,132,.77,NAVY)
        self.txt(15,101,"01   Choose the fit",13,"H",SEA)
        self.txt(111,101,"02   Seat the slides",13,"H",SEA)
        self.lines(15,94,["Start with the coupon and key on sheet 2.","Use one matching tray and two identical jaws.",
                          "Keep the flat shoe underneath each part."],88)
        self.lines(111,94,["Place the guide on a flat, clear tabletop.",
                           "Turn the second jaw 180° around vertical.","Face both flat contact planes inward."],88)
        self.txt(15,74,"03   Set the opening",13,"H",SEA)
        self.txt(111,74,"04   Check release",13,"H",SEA)
        self.lines(15,67,["Place equal stops behind the shoes. Slide","both outward until they just touch the stops.",
                         "Read the gap at the inner faces above the root."],88)
        self.lines(111,67,["Move the empty shoes from the outer backs.","Stop on first contact, rocking or binding.",
                          "Keep fingers clear of the gap. Never squeeze."],88)
        self.rect(15,29,W-30,19,TINT)
        self.txt(19,41,"UNPOWERED    /    LOOSE PARTS    /    NO LOAD",10,"H",SPICE)
        self.txt(19,34,"For a future authorized fit check only. Never mount on a robot, clamp an object or lift a load.",10,width=177)
        self.foot()

    def limits(self):
        self.head(2,"Guide fit","Choose one clearance",
                  "Check the short coupon before selecting a guide. Its key slides along the open channels shown below.")
        x,y = 16,188
        self.rect(x,y,66,34,TINT,NAVY)
        a = x+3.6
        for i,space in enumerate((16.4,16.8,17.2),1):
            self.rect(a-3.6,y,3.6,34,PALE,SEA)
            for j in range(i):
                self.dot(a-1.8,y+7+5*j)
            self.txt(a+space/2,y+16,f"{space:.2f}",9,"H",NAVY,"mid")
            a += space+3.6
        self.rect(a-3.6,y,x+66-a+3.6,34,PALE,SEA)
        self.rect(89,y+3,16,28,HONEY,SPICE)
        self.txt(97,y+17,"KEY",8,"H",SPICE,"mid")
        self.txt(97,y+12,"16",9,"H",SPICE,"mid")
        self.txt(16,182,"01_coupon     /     plan view",9,"B",MUTE)
        self.txt(115,222,"Dots",9,"H",MUTE)
        self.txt(135,222,"Each side",9,"H",MUTE)
        self.txt(163,222,"Tray part",9,"H",MUTE)
        for k,tag in enumerate(("20","40","60")):
            v = 214-k*10
            for i in range(k+1):
                self.dot(117+i*4,v+1)
            self.txt(135,v,"0."+tag,10,"B")
            self.txt(163,v,"tray_"+tag,10,"B")
            self.line(115,v-3,200,v-3,LINE,.17)
        self.txt(115,183,"Start at two dots. No forced fits.",10,"B",SEA)
        self.lines(15,171,["An oversize key or a tight channel can indicate first-layer spread. Record both widths.",
                           "The full 104 mm shoe can still bind in a warped tray. Check both directions at each end."],185)
        self.line(15,158,200,158,LINE)
        self.txt(15,147,"Three opening limits",16,"H")
        self.txt(W-15,147,"Outer wall to outer wall   /   164",9,"B",MUTE,"end")
        for i,(d,g) in enumerate(((34,36),(6,92),(0,104))):
            z = 116-i*30
            self.rect(X-82,z,164,11,TINT,NAVY)
            self.rect(X-82,z,4,11,NAVY)
            self.rect(X+78,z,4,11,NAVY)
            for s in (-1,1):
                if d:
                    self.rect(X+(78-d if s>0 else -78),z,d,11,HONEY,SPICE)
                self.rect(X+(g/2 if s>0 else -g/2-26),z,26,11,PALE,SEA)
                self.line(X+s*g/2,z,X+s*g/2,z+11,SEA,.8)
            self.dimension(X-g/2,X+g/2,z+4.5,str(g))
            lab = f"Two {d} mm stops" if d else "Remove both stops"
            self.txt(X-82,z+14,lab,10,"B",SPICE)
            self.txt(X+82,z+14,("stop_"+str(g)) if d else "Full travel",9,"B",MUTE,"end")
        self.txt(15,44,"The rails mark the inner jaw faces at center and at ±18, ±46 and ±52 mm.",10.4,"B",SEA)
        self.lines(15,37,["The bars show the horizontal stack only. Each shoe is 26 mm from the contact plane to its back.",
                         "The stops limit outward motion. They do not hold the gap. Use one matching pair at a time."],185)
        self.foot()

    def faces(self):
        self.head(3,"Jaw options","What changes at the working face",
                  "Each view looks straight at the inside face. The same shoe and the same 104 mm opening apply to all.")
        profiles = [("broad","Broad","Reference"),
                    ("slim","Slim","Narrowest"),
                    ("wide_seat","Wide seat","Slim toe"),
                    ("medium","Medium","Broad toe")]
        for i,(key,name,note) in enumerate(profiles):
            item = self.proof["checks"]["matched"][key]
            h,n = item["heel_mm"],item["nose_mm"]
            u,v = ((67.5,152),(166,152),(67.5,65),(166,65))[i]
            self.txt(u,v+71,name,13,"H",INK,"mid")
            self.txt(u,v+65,f"{h} heel   /   {n} nose     •     "+note,9,"B",MUTE,"mid")
            self.rect(u-h/2,v,h,44,PALE,SEA)
            self.rect(u-n/2,v+44,n,14,HONEY,SPICE)
            self.line(u-n/2,v+56,u+n/2,v+56,SPICE,.25,(1,1))
            self.dimension(u-h/2,u+h/2,v+18,str(h),SEA)
            self.dimension(u-n/2,u+n/2,v+49,str(n),SPICE)
            self.txt(u,v-5.5,"jaw_"+key,8.7,"B",MUTE,"mid")
        self.line(15,54,200,54,LINE)
        self.txt(15,46,"Read width along the face. Read opening between the two faces.",11,"H",SEA)
        self.lines(15,39,["A narrower nose can miss a side return. It cannot accept a wider object. Allow room for a 16 mm",
                         "heel on each side of the opening and a 4 mm toe on each side at the tip. The heel rises 44 mm.",
                         "Use only a supported, lightweight paper or foam proxy for any later authorized access check."],185)
        self.foot()

    def measurements(self):
        self.head(4,"Worksheet","Start with a mug and its return path",
                  "Use existing dimensions or accessible stationary objects. Record mm and leave unknown entries blank.")
        self.txt(15,224,"01   Outside dimensions",13,"H",SEA)
        self.txt(111,224,"02   Clear space around the mug",13,"H",SEA)
        rows = [("Rim width","Free space on the left"),("Body width at mid-height","Free space on the right"),
                ("Body width near the base","Headroom above the rim"),("Across the handle","Support above floor"),
                ("Overall height","Lip above support"),("Handle opening W × H","Front edge to mug center")]
        rows2 = [("Usable bed W × D","Spoon handle W × thickness"),("Maximum build height","Gap underneath the handle"),
                 ("Nozzle diameter","Resting cuff W × length"),("Typical layer height","Single and folded thickness"),
                 ("Available material","Pile height")]
        for y,group in ((211,rows),(103,rows2)):
            for i,pair in enumerate(group):
                z = y-10*i
                for k,lab in enumerate(pair):
                    x = (15,111)[k]
                    self.txt(x,z,lab,9.6,"B",width=53)
                    self.line(x+54,z-1,x+88,z-1,LINE)
                    self.c.acroForm.textfield(name=f"measure_{y}_{i}_{k}",tooltip=lab,
                        x=(x+54)*self.mm,y=(z-.8)*self.mm,width=34*self.mm,height=6*self.mm,
                        fontSize=10,fillColor=None,borderWidth=0,maxlen=24,forceBorder=False)
        self.rect(15,128,185.9,23,TINT)
        self.txt(19,143,"104 mm minus object width gives the total spare opening in the chosen direction.",10.5,"H",SEA)
        self.txt(19,136,"Divide by two if centered. Include pose and measurement uncertainty. A positive margin cannot prove fit.",9.5,width=177)
        self.txt(15,116,"03   Printer envelope",13,"H",SEA)
        self.txt(111,116,"04   Thin and soft samples",13,"H",SEA)
        self.txt(15,51,"Instrument, resolution and uncertainty",10,"B")
        self.line(81,50,200,50,LINE)
        self.c.acroForm.textfield(name="instrument",tooltip="Instrument, resolution and uncertainty",
                     x=81*self.mm,y=50.25*self.mm,width=119*self.mm,height=6*self.mm,maxlen=64,
                     fontSize=10,fillColor=None,borderWidth=0,forceBorder=False)
        self.lines(15,40,["Keep the completed sheet in a private copy. A width above 104 mm rules out that closing direction.",
                         "See MEASURE.md and blank_dimensions.csv for handles, shelf access and control clearances.",
                         "The separate blank_fit.csv covers future fixture checks. No hardware or print test is requested."],185)
        self.foot()

    def draw(self):
        self.assembly()
        self.limits()
        self.faces()
        self.measurements()
        self.c.save()


def render(kit,edition):
    source = BASE/kit
    p = json.loads((source/"verification.json").read_text())
    check(source.resolve() == source and p["version"] == "cxgrip01" and p["units"] == "mm")
    check(all(sha256((ROOT/k).read_bytes()).hexdigest() == v for k,v in p["inputs"].items()))
    for key,expected in (("tray_40",[164,112,14.8]),("stop_36",[34,102.8,23]),
                         ("stop_92",[6,102.8,23]),("jaw_broad",[26,104,84]),
                         ("key",[16,28,19]),("coupon",[66,34,14.8])):
        check(p["stl"][key]["bounds_mm"] == [[0,0,0],expected])
    check(p["checks"]["guide_limits"] == [.20,.40,.60] and p["checks"]["max_intersection_mm3"] == 0)
    target = BASE/edition
    target.mkdir(mode=0o700)
    with (target/"Guide.pdf").open("xb") as out:
        Guide(p,out).draw()
    print("Wrote four drawing sheets to",target.name)


if __name__ == "__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
          and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.executable) == Path("/usr/bin/python3")
          and re.fullmatch("kit[0-9]{2}",args[-2]) and re.fullmatch("sheets[0-9]{2}",args[-1]))
    if len(args) == 2:
        cool.MODULES += ("hardware.cx_gripper.guide",)
        sys.argv[1:] = ["--light","hardware.cx_gripper.guide","checked",*args]
        cool.main()
    else:
        check(args == ["checked",*args[-2:]])
        render(*args[-2:])
