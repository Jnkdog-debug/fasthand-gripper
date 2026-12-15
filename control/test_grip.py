import unittest
from unittest.mock import patch
from grip import Grip, plan, trial, BusError, IDS


class FakeBus:
    def __init__(self, home, resistance=0):
        self.home=home
        self.torque=1000
        self.enabled=0
        self.target=home
        self.resistance=resistance
        self.max_offset=0

    def sync(self, reg, values):
        raw={i:int.from_bytes(b,'little') for i,b in values.items()}
        if reg==42:
            self.target=raw
            self.max_offset=max(self.max_offset,raw[2]-self.home[2])
        elif reg==40:
            self.enabled=raw[1]
        elif reg==48:
            self.torque=raw[1]
        else:
            raise AssertionError(reg)

    def read_all(self):
        pressed=self.target[2]-self.home[2]>=30
        states={}
        for i,q in self.target.items():
            load=self.resistance if pressed and i in (2,3) else 0
            states[i]=dict(position=q-(6 if load else 0),target=q,enabled=self.enabled,
                           torque=self.torque,mode=4,raw='032e000a1f',moving=0,fault=0,
                           voltage=7.3,temperature=25,reg44=500,speed=0,
                           load_raw=load,current_raw=20)
        return states


class TestGrip(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path=plan(15,10)

    def test_range(self):
        with self.assertRaises(ValueError):
            plan(15,0)
        self.assertTrue(plan(26,0))
        self.assertTrue(plan(15,5))

    def test_feedback(self):
        g=Grip(self.path,.5)
        g.index=40
        def step(load):
            return g.step({i:dict(load_raw=load,target=50,position=44) for i in IDS})
        for _ in range(55):
            step(60)
        self.assertEqual(g.index,52)
        for _ in range(8):
            step(140)
        self.assertLess(g.index,52)
        with self.assertRaises(BusError):
            for _ in range(5):
                step(0)

    def test_end_states(self):
        for load in (0,90,230):
            bus=FakeBus(self.path[0],load)
            clock=[0.]
            def sleep(dt):
                clock[0]+=dt
            with patch('grip.snapshot',lambda b:b.read_all()),patch('grip.time.sleep',sleep),patch('grip.time.monotonic',lambda:clock[0]):
                def run():
                    return trial(bus,Grip(self.path,.5),False,2,dict(rows=[]))
                if load==230:
                    self.assertRaises(BusError,run)
                else:
                    self.assertEqual(run(),'contact_detected' if load else 'no_contact')
                    self.assertEqual(bus.target,bus.home)
            self.assertEqual((bus.enabled,bus.torque),(0,1000))

    def test_borderline_and_blocked(self):
        for other,err,ok in [(44,5,True),(0,0,False),(44,0,False),(32,6,False)]:
            g=Grip(self.path,1)
            s={2:dict(load_raw=52,target=100,position=94),
               3:dict(load_raw=other,target=100,position=100-err)}
            if ok:
                self.assertEqual([g.step(s) for _ in range(5)],
                                 ['settling','settling','checking','checking','contact'])
            else:
                with self.assertRaises(BusError):
                    for _ in range(10):
                        g.step(s)
            self.assertEqual(g.index,0)

    def test_cap_switch(self):
        for resistance,expected in [(90,[200,250,200,1000]),(0,[200,1000])]:
            bus=FakeBus(self.path[0],resistance)
            with patch('grip.snapshot',lambda b:b.read_all()),patch('grip.time.sleep'),patch.object(bus,'sync',wraps=bus.sync) as sync:
                trial(bus,Grip(self.path,.5),False,.01,dict(rows=[]),200,250)
                self.assertEqual([int.from_bytes(values[1],'little') for (reg,values),_ in sync.call_args_list if reg==48],expected)

    def test_longer_stroke(self):
        g=Grip(self.path,1,2)
        g.index=20
        for _ in range(65):
            g.step({i:dict(load_raw=60,target=1500,position=1494) for i in IDS})
        self.assertEqual(g.index,36)
        with self.assertRaises(ValueError):
            Grip(self.path,1,2.1)
