"""E3/E4 契约。观测、动作链、终止语义、对称性和冻结权重。"""
import unittest

import numpy as np
import torch

from e0 import load_plan
from returns_v4 import GAMMA, discount, gae, rewards, running, end_bonus
from student import ROOT, sample
from v4 import OBS,PRIV,actor,baseline,check,load,roll
from value_v4 import Value


class TestOnline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        cls.w=baseline()
        cls.cases=load_plan()[10:12]
        cls.cases[1]["spec"]["half"]=True

    def simulate(self,sigma=0.,**kwargs):
        return roll(self.cases,self.w,np.random.default_rng(17),sigma,jobs=2,**kwargs)

    def test_identity(self):
        b=self.simulate(record=True)
        ref,x,_=sample([c["spec"] for c in self.cases],self.w,200,jobs=2)
        self.assertEqual([{k:v for k,v in i.items() if k!="ticks"}for i in ref],
                         [{k:v for k,v in i.items() if k!="cut"}for i in b.rows])
        np.testing.assert_array_equal(b.states[:,:-1,:OBS],x[:,:,:OBS])
        np.testing.assert_array_equal(b.trace[:,:,12:16],b.trace[:,:,16:20])
        np.testing.assert_allclose(np.tanh(b.raw),x[:,:,OBS:],atol=2e-7)
        np.testing.assert_allclose(b.cost.sum(1)[:,0],16,rtol=5e-5)
        np.testing.assert_allclose(b.cost.sum(1)[:,12]*1000,[i["ball_peak_mm"] for i in b.rows],atol=2e-5)
        rewards(b)

    def test_policy(self):
        net=actor(self.w,"cpu")
        self.assertTrue(net.bounded)
        np.testing.assert_array_equal(net.export(),self.w)
        with self.assertRaises(ValueError):
            load(ROOT/"reference/rl-e25f/noise-1249002.npz")
        with self.assertRaises(ValueError):
            check(self.w[:-1])
        b=self.simulate([.02,.02,.01,.01],record=True)
        s=torch.from_numpy(b.states[:,:-1]).clone()
        v=Value("D")
        with torch.no_grad():
            mean=net.mean(s[:,:,:OBS])
            np.testing.assert_allclose(mean,b.mu,atol=2e-5)
            torch.testing.assert_close(v(s),v(v.reflect(s)))
            s[:,:,OBS:]=torch.randn_like(s[:,:,OBS:])
            torch.testing.assert_close(net.mean(s[:,:,:OBS]),mean,rtol=0,atol=0)
        self.assertEqual(s.shape[-1],OBS+PRIV)
        self.assertGreater(abs(b.trace[:,:,16:20]-b.trace[:,:,12:16]).max(),.05)
        np.testing.assert_array_equal(b.trace[:,0::5,4:8],b.trace[:,4::5,4:8])
        short=self.simulate([.02,.02,.01,.01],ends=[1450,1500])
        for i,n in enumerate(short.lengths):
            self.assertTrue(short.rows[i]["cut"])
            self.assertIsNone(short.rows[i]["pass"])
            np.testing.assert_array_equal(short.states[i,:n+1],b.states[i,:n+1])
            np.testing.assert_array_equal(short.raw[i,:n],b.raw[i,:n])
            np.testing.assert_array_equal(rewards(short)[i,:n],rewards(b)[i,:n])

    def test_cost(self):
        c=np.zeros((200,13))
        c[:,0]=.005
        c[:,1]=.1*.005
        c[:,2]=.03*.005
        c[0,-1]=.02
        half=np.repeat(c/2,2,axis=0)
        self.assertAlmostEqual(running(half).sum(),running(c).sum())
        self.assertAlmostEqual(running(c).sum(),-1.14/(1+1.14/6)-.4)
        for j in [1,4,8,10,11]:
            d=c.copy()
            d[:,j]+=.001
            self.assertLess(running(d).sum(),running(c).sum())
        # Even the worst capped 16 s running loss cannot exceed the immediate failure loss.
        self.assertGreater(discount(np.full(3200,-.005*6),GAMMA)[0]-20*.2,-50.)
        def end(kind,cut=False):
            return end_bonus(dict(end=kind,cut=cut,valid=True))
        self.assertLess(end("rim",True),end("running",True))
        self.assertLess(end("running",True),end("time"))
        with self.assertRaises(ValueError):
            end("numeric")

    def test_boundary(self):
        r=np.array([1.,2.])
        v=np.array([.3,.5,4.])
        self.assertAlmostEqual(gae(r,v,True)[1][-1],2+4*GAMMA,places=5)
        self.assertAlmostEqual(gae(r,v,False)[1][-1],2,places=5)
        self.assertEqual(gae(r,v,False)[1][0],gae(r,np.array([.3,.5,8.]),False)[1][0])


if __name__=="__main__":
    unittest.main()
