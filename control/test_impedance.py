import struct
import unittest
from unittest.mock import patch

import impedance as imp


class ImpedanceTest(unittest.TestCase):
    def setUp(self):
        self.goals = imp.fixture()
        self.loop = imp.Spring(self.goals)

    def test_spring_and_cap(self):
        for sign in (-1, 1):
            loop = imp.Spring(self.goals)
            shifted = {i:q+sign*18 for i,q in self.goals.items()}
            for n in range(1, 7):
                out = loop.step(shifted, .04)
                for i in imp.IDS:
                    self.assertEqual(out[i]-self.goals[i], -sign*min(n, 4))

    def test_damping(self):
        self.loop.step(self.goals, .04)
        shifted = dict(self.goals)
        shifted[2] -= 10
        self.assertEqual(self.loop.step(shifted,.04)[2], self.goals[2]+1)
        for _ in range(20):
            self.loop.step(shifted,.04)
        self.assertEqual(self.loop.command[2], self.goals[2]+2)
        for _ in range(20):
            self.loop.step(self.goals,.04)
        self.assertEqual(self.loop.command, self.goals)

    def test_guard(self):
        for dt,error in [(.15,0),(.04,19)]:
            with self.assertRaises(imp.BusError):
                self.loop.step({i:q+error for i,q in self.goals.items()}, dt)

    def trial(self, active, fault=False):
        goals = self.goals
        initial = {i:dict(raw='032e000a1f',mode=4,moving=0,target=q,
                          position=q,reg44=0,speed=1000,torque=1000) for i,q in goals.items()}
        class Bus:
            def __init__(self):
                self.targets = goals.copy()
                self.calls = []
            def read(self,i,addr,n):
                if fault and self.calls:
                    raise imp.BusError('lost')
                b = bytearray(n)
                b[0],b[22],b[23] = 1,73,30
                struct.pack_into('<H',b,2,self.targets[i])
                struct.pack_into('<H',b,16,goals[i]-8)
                return b
            def sync(self,addr,values):
                self.calls.append(addr)
                if addr==42:
                    self.targets={i:int.from_bytes(v,'little') for i,v in values.items()}
        bus=Bus()
        with patch.object(imp,'snapshot',return_value=initial):
            if fault:
                with self.assertRaises(imp.BusError):
                    imp.run(bus,.16,active)
                self.assertEqual(bus.calls[-1],40)
            else:
                imp.run(bus,.16,active)
                self.assertEqual(bus.targets,goals)
                self.assertEqual(bool(bus.calls),active)

    def test_exit(self):
        self.trial(False)
        self.trial(True)
        self.trial(True,True)
