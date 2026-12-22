"""Static outer graph for cxpush01, with the registered physics and audits unchanged.

The outer conditional graph rejected a memory allocation on this driver.
Only change how the outer loop is recorded. Leave all solver loops intact.
The original CPU input manifests bind patch_warp.py byte for byte.
"""
from unittest.mock import patch

from . import patch_warp as original
from .co_run import require


class Fixed(original.Stroke):
    width = 5

    def __init__(self, kind):
        outer_calls = 0
        warp_loop = original.wp.capture_while

        def capture(condition, *args, **kwargs):
            nonlocal outer_calls
            if condition is not getattr(self, "again", None):
                return warp_loop(condition, *args, **kwargs)
            require(outer_calls == 0 and not args and set(kwargs) == {"while_body"})
            outer_calls += 1
            for _ in range(self.width):
                kwargs["while_body"]()

        # Scoped to construction inside this isolated single-worker process.
        with patch.object(original.wp, "capture_while", capture):
            super().__init__(kind)
        require(outer_calls == 1 and original.wp.capture_while is warp_loop)


def run(folder):
    with patch.object(original, "Stroke", Fixed):
        result = original.run(folder)
    count, remainder = divmod(original.fit.STEPS, Fixed.width)
    require(not remainder and count == 6000 and result["steps"] == result["repeat_steps"] == 2100000
            and max(result["scratch_bytes"].values()) <= result["reserved_each"] == 256*2**20)
    result.update(graph_width=Fixed.width, submissions_per_stroke=count)
    return result
