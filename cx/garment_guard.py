"""Register only cxcloth15 while preserving the measured cxpace01 launchers."""
import sys

NAMES = ("short0","short1","long1","long0")


def select(args):
    if args==["check"] or (len(args)==2 and args[0] in ("audit-grip","audit-full")
                            and args[1] in NAMES):
        return "cpu",args
    if len(args)==1:
        for name in NAMES:
            if args[0]==f"cloth-view-{name}-full":
                return "view",[name]
            for stage in ("grip","full"):
                for tail in (("", "-resume") if stage=="grip" else ("-resume",)):
                    if args[0]==f"cloth-garment-{name}-{stage}{tail}":
                        return "gpu",[stage,name]+(["--resume"] if tail else [])
    raise ValueError("Use only registered garment studies")


def main():
    mode,command = select(sys.argv[1:])
    if mode=="cpu":
        from . import cool
        cool.MODULES += ("cxcloth.transfer",)
        sys.argv[1:] = ["--light","cxcloth.transfer",*command]
        cool.main()
    else:
        from . import device
        job = sys.argv[1]
        if job in device.TASKS:
            raise ValueError("Unexpected collision in registered studies")
        module = "cxcloth.transfer_view" if mode=="view" else "cxcloth.transfer"
        device.TASKS[job] = (module,*command)
        sys.argv.append("--light")
        device.main()


if __name__=="__main__":
    main()
