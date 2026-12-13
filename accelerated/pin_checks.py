"""Tests for the optional Warp runtime, exercised without a CUDA driver."""
import numpy as np
import unittest
import warp as wp

from robot.elastic import D,pin_constants,pin_force,target_arc
from robot.pin_law import Pin,CENTER,FITS,SORTED
from robot.pin_port import solve
from scripts.pin_port import cases,COMMON


@wp.kernel
def probe(parameters:wp.vec4d,mu:D,request:wp.array2d(dtype=D),answer:wp.array2d(dtype=D)):
    i=wp.tid()
    answer[i,0]=pin_force(parameters,mu,request[i,0],request[i,1])
    answer[i,1]=target_arc(request[i,2])


class Port(unittest.TestCase):
    def test_signed_load_and_inverse(self):
        d=np.array([[sgn*x*.001,v,n] for sgn in (-1.,1.) for x in
                    (0.,.015,.03,.048,.09,.54,1.16,1.21,1.29,2.25,2.65)
                    for v in (-.029,0.,.033) for n in (0.,1.07,2.3,12.,20.,31.5,36.)])
        with wp.ScopedDevice("cpu"):
            raw=wp.array(d,dtype=D)
            output=wp.zeros((len(d),2),dtype=D)
            for name in [*FITS,*SORTED]:
                pin=Pin(name)
                wp.launch(probe,len(d),inputs=[pin_constants(pin),pin.mu,raw,output])
                expected=[[pin.apply(x,v,[0.,0.],0,1),CENTER.travel(n)] for x,v,n in d]
                np.testing.assert_allclose(output.numpy(),expected,rtol=0.,atol=1.e-11)

    def test_free_to_loaded_contact(self):
        data=list(cases())
        self.assertEqual(len(data),162)
        for index in (0,33,70,110,160):
            r={}
            solve(dict(COMMON,**data[index],device="cpu"),r)
            m=r["metrics"]
            self.assertLess(max(m["peak_error_nN"],m["warp_error_nN"]),1.)
            for k in ("native","warp"):
                self.assertGreater(m[k]["touch_ms"],150.)
                self.assertGreater(m[k]["last_ms"],m["release_s"]*1000.)
                self.assertGreater(m[k]["final_mm"],3.)
            if index==33:
                self.assertIn("regulation",m["warp_flags"])
                self.assertNotIn("regulation",m["native_flags"])
                self.assertIn("seat_N",m["agreement_flags"])
                self.assertEqual(r["outcome"],"fail")
