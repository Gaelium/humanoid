"""Run the normal unittest discovery by module on independent worker processes."""
import argparse
from concurrent.futures import ProcessPoolExecutor,as_completed
from contextlib import redirect_stdout,redirect_stderr
from io import StringIO
from time import perf_counter
import unittest


def cases(suite):
    for test in suite:
        if isinstance(test,unittest.TestSuite):
            yield from cases(test)
        else:
            yield test


def check(names):
    text=StringIO()
    with redirect_stdout(text),redirect_stderr(text):
        suite=unittest.defaultTestLoader.loadTestsFromNames(names)
        if [t.id() for t in cases(suite)]!=names:
            raise ValueError(f"Discovery changed for {names[0]}")
        result=unittest.TextTestRunner(stream=text).run(suite)
        return result.wasSuccessful(),result.testsRun,len(result.skipped),text.getvalue()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers",type=int,default=4,choices=range(1,9))
    args=parser.parse_args()
    start=perf_counter()
    modules={}
    for t in cases(unittest.defaultTestLoader.discover(".")):
        modules.setdefault(type(t).__module__,[]).append(t.id())
    passed=True
    ran=skipped=0
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs={pool.submit(check,names):module for module,names in modules.items()}
        for job in as_completed(jobs):
            ok,count,skip,details=job.result()
            if not ok or skip:
                print(jobs[job],details,flush=True)
            ran+=count
            skipped+=skip
            passed&=ok
    if not ran or ran!=sum(map(len,modules.values())):
        raise RuntimeError("Missing native tests")
    print(f"Ran {ran} tests in {perf_counter()-start:.2f}s, {skipped} skipped")
    print("OK" if passed else "FAILED")
    return int(not passed)


if __name__=="__main__":
    raise SystemExit(main())
