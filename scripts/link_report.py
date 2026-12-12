"""Count gate correctness separately from uninterrupted simulated service."""
from scripts.floor_report import E,data,style,plt
from scripts.drive_report import wilson,score
from robot.storage import Budget
from robot.link import evaluate,stream
from robot.ledger import digest
import numpy as np


def collect(name,loss,delay,stride):
    found=[]
    for r in data(name):
        c=r["initial"]
        if c["task"]=="drop" and (c["loss"],c["delay"],c.get("stride",20))==(loss,delay,stride):
            found.append(r)
    assert len(found)==100 and len({r["seed"] for r in found})==100
    return found


def main():
    baseline = data("watchdog")
    short = data("rate")
    long = data("sustain")
    assert [len(g) for g in (baseline,short,long)]==[1300,1200,400]
    assert set(r["seed"] for r in short).isdisjoint(r["seed"] for r in long)
    lines=["# F7a–b · command gate and link availability", "",
           "A watchdog pass means a correct response under the local rules. A",
           "communication timeout interrupts the job, even when protection works.",
           "Streams use integer milliseconds with loss and uniform integer delay.",
           "The first few messages establish motion before faults are injected.", "",
           "| Gate test | Correct response | Unexpected restarts |",
           "|---|---:|---:|"]
    for title,g in [("Original",baseline),("Rate comparison",short),("40 seconds",long)]:
        restarts=sum(r["metrics"]["stale_restarts"] for r in g)
        lines.append(f"| {title} | {score(g)} | {restarts} |")
    lines += ["","## Directed faults in the original streams", "",
              "Worst time in milliseconds from the fault. Command distances integrate",
              "the output velocity fraction and exclude inertia, slip and brake lag.",
              "The unchecked distance assumes the last 300 mm/s request until the",
              "end of the 1.8 s trace.", "",
              "| Fault | Pass | Ramp or inhibit | Drive inhibit | Requested mm | Unchecked mm |",
              "|---|---:|---:|---:|---:|---:|"]
    tasks=["disconnect","burst","chain","feedback","deadline","invalid","overload","limit"]
    for task in tasks:
        group=[r for r in baseline if r["initial"]["task"]==task]
        assert len(group)==100
        vals=[max(r["metrics"][k] for r in group) for k in
              ("stop_after_cut_ms","inhibit_after_cut_ms","wheel_request_mm","unprotected_wheel_mm")]
        lines.append(f"| {task} | {score(group)} | {vals[0]} | {vals[1]} | {vals[2]:.2f} | {vals[3]:.2f} |")
    lines+=["","## Uninterrupted streams", "",
            "Each cell contains 100 resets. The original and matched short sets run",
            "for 1.8 s. In the matched set the rates share transmission slots and",
            "seeds. The longer test uses new seeds. The 95% Wilson interval covers",
            "40 s service only. These are synthetic streams, with no measurements of",
            "actual Wi-Fi performance or microcontroller execution time.", "",
            "| Loss | Delay | Original 50 Hz | 50 Hz | 100 Hz | 200 Hz | 40 s at 200 Hz | 95% |",
            "|---|---|---:|---:|---:|---:|---:|---:|"]
    successes=[]
    for loss,delay in [(.02,10),(.10,10),(.40,10),(.02,45)]:
        sets=[collect("watchdog",loss,delay,20)]+[collect("rate",loss,delay,k) for k in (20,10,5)]
        sets.append(collect("sustain",loss,delay,5))
        good=[sum(r["metrics"]["complete"] for r in g) for g in sets]
        successes.append(good)
        lines.append(f"| {loss:.0%} | {delay} ms | "+" | ".join(f"{n}/100" for n in good)+f" | {wilson(good[-1],100)} |")
    example=max((r for r in baseline if r["initial"]["task"]=="disconnect"),
                 key=lambda r:r["metrics"]["inhibit_after_cut_ms"])
    lines += ["",f"Longest disconnect response example `{example['id']}`.",
              "The [analysis](../scripts/link_report.py) uses every row of the",
              "[watchdog](configs/watchdog.json), [rate](configs/rate.json) and",
              "[sustain](configs/sustain.json) inputs. The shards in [runs](runs)",
              "contain 100 consecutive cases apiece. See the [controller](../native/supervisor.hpp).", ""]
    (E/"link.md").write_text("\n".join(lines))
    style()
    fig,(a,b)=plt.subplots(1,2,figsize=(10.9,4.35))
    fig.subplots_adjust(left=.075,right=.968,top=.80,bottom=.21,wspace=.27)
    fig.text(.044,.936,"Disconnect response     /     protection and availability",fontsize=14,weight="bold")
    events,cut,_,_=stream(example["initial"])
    assert digest(events.tobytes())==example["assets_sha256"]
    out=evaluate(events)
    t=np.arange(len(events))-cut
    a.axvline(0,color="#b44b29",ls="--")
    a.plot(t,out[:,3],color="#00776b",lw=2,label="Velocity request")
    a.plot(t,out[:,4],color="#4564a4",lw=1.4,ls=":",label="Drive enable")
    a.set_xlim(-22,170)
    a.set_xlabel("Time from disconnect (ms)")
    a.set_ylabel("Fraction of command")
    a.set_title("A    Longest disconnect example",loc="left")
    a.legend(frameon=False,loc="lower left",fontsize=9)
    for j,color in enumerate(["#b44b29","#4564a4","#00776b"]):
        b.bar(np.arange(4)+(j-1)*.245,np.array(successes)[:,1+j],.24,color=color,label=f"{50*2**j} Hz")
    b.set_xticks(range(4),["2%\n10 ms","10%\n10 ms","40%\n10 ms","2%\n45 ms"])
    b.set_ylabel("Uninterrupted streams out of 100")
    b.set_ylim(0,128)
    b.set_title("B    Matched 1.8 s streams",loc="left")
    b.legend(frameon=False,ncol=3,fontsize=9)
    fig.text(.045,.035,"Simulation only. Gate output precedes motor response. Labels below bars show loss and maximum delay.",fontsize=9)
    svg=E/"figures"/"link.svg"
    fig.savefig(svg,metadata={"Date":None})
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines())+"\n")
    plt.close(fig)


if __name__=="__main__":
    with Budget().reserve(15000000):
        main()
