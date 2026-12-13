"""F41d. Separate native target samples from a viewer rasterization diagnostic."""
import json
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory
import numpy as np
from PIL import Image

from scripts import print_cards as card, track_pattern as track
from scripts.cloth_report import E,save,style,plt,COLORS,write_table
from robot.ledger import hash_file
from robot.storage import Budget

TABLES=("read_pattern","read_fit","read_angles")
RASTER=E/"print_raster.json"


def raster():
    with TemporaryDirectory(dir=card.OUT) as wd:
        path=Path(wd)/"corner"
        source=card.OUT/card.TEST
        args=["pdftoppm","-f","1","-singlefile","-gray","-r","600","-x","450","-y","1350",
              "-W","1200","-H","1200"]
        run(args+[str(source),str(path)],check=True)
        version=run(["pdftoppm","-v"],capture_output=True,check=True,text=True).stderr.splitlines()[0]
        with Image.open(path.with_suffix(".pgm")) as img:
            raw=np.array(img)
        ref=card.gray(600)
        assert raw.shape==ref.shape
        return dict(pdf_sha256=hash_file(source),renderer=version,command=args,
                    pixels=int(raw.size),changed=int((raw!=ref).sum()),changed_class=int(((raw>128)!=(ref>128)).sum()),
                    max_change=int(np.max(np.abs(raw.astype(int)-ref))))


def plot(tables):
    rows,_,traces=tables
    fig,(a,b)=plt.subplots(1,2,figsize=(12.4,5.75),gridspec_kw={"width_ratios":(1.05,1.)})
    fig.subplots_adjust(left=.074,right=.98,bottom=.24,top=.77,wspace=.26)
    fig.text(.024,.923,"Finer dots leave a small margin for mounting error",size=16,weight="bold")
    fig.text(.024,.863,"10 periods per revolution    /    720 validation angles per face    /    assumed light response    /    no physical print measurements",size=9.4,color="#465d6b")
    for i,dpi in enumerate((600,1200)):
        subset=[x for x in traces if x["pattern"]=="screen" and x["dpi"]==dpi and x["case"]=="nominal" and x["angle_deg"]<90.]
        a.plot([r["angle_deg"] for r in subset],[r["input_um"] for r in subset],
               c=COLORS[1-i],lw=1.4,label=f"{dpi:,} dpi")
    a.legend(loc="upper right",frameon=False,fontsize=9,ncol=2)
    a.set(xlabel="Input angle (degrees)",ylabel="Input error at 10 mm pitch radius (µm)",ylim=(-6.4,8.5),xlim=(0.,90.),xticks=list(range(0,91,15)))
    b.axhspan(25.,43.,color="#f4eee7")
    b.axhline(25.,ls="--",c="#765b4e",lw=1.1)
    keys=("nominal","shaft","label","tab")
    for i,dpi in enumerate((600,1200)):
        def values(case):
            return [x["combined_um"] for x in rows if x["pattern"]=="screen" and x["dpi"]==dpi and x["case"]==case]
        for j,k in enumerate(keys):
            val=values(k)
            pos=j+(i-.5)*.3
            b.plot([pos,pos],[min(val),max(val)],lw=2,c=COLORS[1-i])
            b.scatter([pos],[val[0]],s=48.,zorder=6,color=COLORS[1-i],edgecolors="white",lw=.6)
    b.set(xlabel="Single perturbation",ylabel="Two-face error budget used (µm)",xticks=range(4),
          xticklabels=("Centered","Shaft\n50 µm","Label\n50 µm","One tab\n25 µm"),xlim=(-.52,3.52),ylim=(19.,43.))
    b.text(.04,25.54,"25 µm limit",size=8.2,color="#775641")
    fig.text(.026,.092,"Left   /   One quarter turn at 0.50 mm spot width.      Right   /   Dot at 0.50 mm. Range across three assumed Gaussian widths from 0.40 to 0.60 mm.",size=8.9,color="#405a69")
    fig.text(.026,.045,"The budget adds both peak magnitudes, fast timing and a 0.5% residual per channel. Shaded values exceed the dry four-load screen.",size=8.9,color="#405a69")
    save(fig,"read_pattern")


def verify(data):
    rows,gains,angles=data
    assert len(rows)==60 and len(angles)==5760 and len(gains)==48
    assert all(x["in_clipped"]==x["out_clipped"]==0 for x in rows)
    for key,dpi in track.PATTERNS:
        base=[x for x in rows if (x["pattern"],x["dpi"])==(key,dpi)]
        plain=[x for x in base if x["case"] not in ("tab","blocked")]
        assert len(base)==15 and len(plain)==9
        assert sum(x["budget_gate"] for x in plain)==(9 if key=="continuous" or dpi==1200 else 0)
        assert all(not r["budget_gate"] for r in base if r["case"]=="blocked")
    fail=[x for x in rows if x["dpi"]==1200 and x["case"]=="tab"]
    assert len(fail)==3 and not any(x["budget_gate"] for x in fail)


if __name__=="__main__":
    with Budget().reserve(80_000_000):
        card.verify(json.loads(card.DATA.read_text()),True)
        tables=track.results()
        verify(tables)
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        style()
        plot(tables)
        report=raster()
        print(report)
        card.write_bytes(RASTER,(json.dumps(report,indent=2)+"\n").encode())
