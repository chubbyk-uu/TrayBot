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

    def test_ppo(self):
        from ppo_v4 import surrogate, course
        from value_data import SIGMA
        std = torch.tensor(SIGMA)
        old = torch.zeros(2,4)
        mean = old.clone().requires_grad_()
        action = torch.full_like(old,.01)
        adv = torch.tensor([1.,-1.])
        loss = surrogate(action,mean,old,old,std,adv,.02)
        self.assertEqual(loss.item(),0.)
        loss.backward()
        self.assertTrue(torch.all(mean.grad[0]<0) and torch.all(mean.grad[1]>0))
        shifted = old+std
        penalty = (surrogate(action,shifted,old,old,std,adv,.02)
                   - surrogate(action,shifted,old,old,std,adv,0))
        self.assertAlmostEqual(float(penalty),.04,places=6)
        groups = course()
        self.assertEqual(len(groups),100)
        for cases,ends in groups:
            self.assertEqual(len(cases),20)
            self.assertEqual(ends[:6],[3200]*6)
            self.assertTrue(all(1400<=n<=1600 for n in ends[6:]))

    def test_challenge(self):
        c = load_plan()[22]
        b = roll([c],self.w,np.random.default_rng(0),0,record=True)
        costs = b.cost[0]
        self.assertTrue(np.all(costs[:,0]>0))
        self.assertAlmostEqual(float(costs[:,0].sum()),16,places=4)
        # A stationary robot on this forward command and an excursion off the path cost more.
        parked = np.zeros_like(costs)
        parked[:,0] = .005
        parked[600:2200,1] = .005*c["spec"]["speed"]
        parked[600:2200,2] = .005*(c["spec"]["speed"]-.07)
        self.assertLess(running(parked).sum(),running(costs).sum())
        detour = costs.copy()
        detour[600:2200,8] += .005*.15
        self.assertLess(running(detour).sum(),running(costs).sum())

    def test_mse_and_ratio(self):
        from ppo_v4 import surrogate, torque_mse, kl
        from torch.distributions import Normal
        x=torch.tensor([[.01,-.02,.03,-.01]],dtype=torch.float64)
        y=torch.zeros_like(x)
        a=x*.25
        phys=x.tanh()*torch.tensor([8,8,4,4])
        torch.testing.assert_close(torque_mse(x,y),phys.square().mean(-1))
        for scale in (1.,2.):
            std=scale*torch.tensor([.04,.04,.015,.015],dtype=x.dtype)
            log_ratio=(Normal(x,std).log_prob(a)-Normal(y,std).log_prob(a)).sum(-1)
            torch.testing.assert_close(log_ratio,kl(a,y,std)-kl(a,x,std))
            loss=surrogate(a,x,y,y,std,torch.zeros(1),1.,mse=True)
            torch.testing.assert_close(loss,phys.square().mean())

    def test_dual(self):
        from critic_b import Dual
        from reward_b import GAMMA as task_gamma,RISK,advantage,split_rewards
        from pool_b import course as cases_b
        m=Dual()
        x=torch.randn(3,OBS+PRIV)
        torch.testing.assert_close(m(x),m(m.reflect(x)))
        r=np.array([[0.,0.],[-.1,-50.]])
        v=np.array([[.1,.2],[.3,.4],[.5,.6]])
        for cut in (False,True):
            a,t=advantage(r,v,cut,1.)
            g=np.array([task_gamma,RISK])
            final=r[-1]+g*v[-1]*cut
            np.testing.assert_allclose(t[-1],final,atol=1e-5)
            np.testing.assert_allclose(t[0],final*g,atol=1e-5)
            np.testing.assert_allclose(a,(t-v[:-1]).sum(1),atol=1e-5)
        b=self.simulate(ends=[1500,1500])
        rb=split_rewards(b)
        self.assertTrue(np.all(rb[...,1]==0))
        for batch,ends in cases_b("btrain",400):
            self.assertEqual(len(batch),20)
            self.assertEqual(ends.count(3200),12)
            self.assertTrue(all(r["spec"]["kind"]!="flat" or "challenge" in r["spec"] for r in batch[4:]))

    def test_boundary(self):
        r=np.array([1.,2.])
        v=np.array([.3,.5,4.])
        self.assertAlmostEqual(gae(r,v,True)[1][-1],2+4*GAMMA,places=5)
        self.assertAlmostEqual(gae(r,v,False)[1][-1],2,places=5)
        self.assertEqual(gae(r,v,False)[1][0],gae(r,np.array([.3,.5,8.]),False)[1][0])


if __name__=="__main__":
    unittest.main()
