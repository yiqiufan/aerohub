#!/usr/bin/env python3
"""Deterministic lifecycle probes, using real encoding, injected transport results.

Does not validate GPU, ROS transport, physical safety or Behavior execution.
"""
import asyncio
from dataclasses import replace
import json
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_adapter/native/navigation_runner/python'))
from navrl_cycle import Execution, Snapshot, NavigationCycle, Rejected, ObservationExpired


class CycleTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.ros=10_000_000_000;self.wall=100.
        self.cycle=NavigationCycle(lambda:self.ros,wall_now=lambda:self.wall)
        self.execution=Execution('session','token',1,(3.,0.,1.),(1.,0.,0.),.5)
        self.cycle.activate(self.execution)
        angles=np.arange(36)*np.pi/18
        rays=[(4*np.cos(a),4*np.sin(a),1.) for a in angles for _ in range(4)]
        self.snapshot=Snapshot('earth',self.ros,self.ros,self.ros,(0.,0.,1.),(0.,0.,0.),tuple(rays),(),True)
        self.inference_calls=0;self.safety_calls=0

    def advance(self,seconds,*,freeze=False):
        self.wall+=seconds
        if not freeze:self.ros+=round(seconds*1e9)

    async def infer(self,encoded):
        self.inference_calls+=1
        return [.2,.1,0.]

    async def safety(self,snapshot,preferred,limit):
        self.safety_calls+=1
        return np.asarray(preferred)*min(1.,limit/max(np.linalg.norm(preferred),1e-6))

    def blocked(self):
        rays=list(self.snapshot.raypoints);rays[1]=(2.,0.,1.)
        return replace(self.snapshot,raypoints=tuple(rays))

    async def test_exact_inference_cache_keeps_source_and_rechecks_safety(self):
        self.cycle.exact_inference_cache=True
        snapshot=self.blocked()
        first=await self.cycle.compute(snapshot,self.infer,self.safety)
        self.advance(.02)
        second=await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertTrue(self.cycle.inference_cache_hit)
        self.assertEqual(self.inference_calls,1)
        self.assertEqual(self.safety_calls,2)
        self.assertEqual(first.observation_ns,second.observation_ns)
        self.assertGreater(second.computed_ns,first.computed_ns)
        self.advance(.19)
        with self.assertRaises(ObservationExpired):
            await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertEqual(self.inference_calls,1)
        self.assertEqual(self.safety_calls,2)

    async def test_exact_inference_cache_invalidates_sources_inputs_and_execution(self):
        self.cycle.exact_inference_cache=True
        snapshot=self.blocked()
        await self.cycle.compute(snapshot,self.infer,self.safety)
        await self.cycle.compute(replace(snapshot,state_ns=snapshot.state_ns-1),self.infer,self.safety)
        self.assertEqual(self.inference_calls,2)
        await self.cycle.compute(replace(snapshot,position=(.1,0.,1.)),self.infer,self.safety)
        self.assertEqual(self.inference_calls,3)
        self.cycle.activate(self.execution)
        await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertEqual(self.inference_calls,4)
        self.cycle.revoke();self.assertIsNone(self.cycle.inference_memo)

    async def test_failed_or_late_inference_is_never_memoized(self):
        self.cycle.exact_inference_cache=True
        async def failed(encoded):raise Rejected('real model failure')
        with self.assertRaises(Rejected):
            await self.cycle.compute(self.blocked(),failed,self.safety)
        self.assertIsNone(self.cycle.inference_memo)
        async def late(encoded):
            self.advance(.21)
            return [.2,0.,0.]
        with self.assertRaises(Rejected):
            await self.cycle.compute(self.blocked(),late,self.safety)
        self.assertIsNone(self.cycle.inference_memo)

    async def test_acknowledged_speed_above_one_preserves_safety_limit(self):
        # The Behavior session is the speed authority; do not reimpose an old
        # deployment default after it has accepted a higher requested speed.
        for speed in (1.25,1.5,1.75,2.):
            self.cycle.activate(replace(self.execution,max_speed=speed,goal=(6.,0.,1.)))
            async def safety(snapshot,preferred,limit):
                self.assertEqual(limit,speed)
                return preferred
            command=await self.cycle.compute(self.snapshot,self.infer,safety)
            self.assertAlmostEqual(np.linalg.norm(command.velocity),speed)
            async def overspeed(*args):return (speed+.01,0.,0.)
            with self.assertRaises(Rejected):
                await self.cycle.compute(self.snapshot,self.infer,overspeed)
        for speed in (0.,-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):
                self.cycle.activate(replace(self.execution,max_speed=speed,goal=(6.,0.,1.)))

    async def test_terminal_approach_caps_preference_before_safety(self):
        for distance in (4.,2.5,.8):
            for policy in (False,True):
                self.cycle.activate(replace(self.execution,max_speed=2.,goal=(distance,0.,1.),arrival_radius=.6))
                snapshot=self.blocked() if policy else self.snapshot
                calls=[]
                async def infer(encoded):return (2.,0.,0.)
                async def safety(actual,preferred,limit):
                    calls.append((preferred.copy(),limit))
                    self.assertIsNotNone(actual.state_ns)
                    self.assertLessEqual(np.linalg.norm(preferred),limit+1e-12)
                    return preferred
                result=await self.cycle.compute(snapshot,infer,safety)
                expected=2. if distance>3. else min(1.,distance)
                self.assertEqual(calls[0][1],expected)
                self.assertAlmostEqual(np.linalg.norm(result.velocity),expected)
                self.assertEqual(result.observation_ns,snapshot.state_ns)
                async def invalid_safety(*args):return (expected+.01,0.,0.)
                with self.assertRaises(Rejected):
                    await self.cycle.compute(snapshot,infer,invalid_safety)

    async def test_policy_radius_adaptation_preserves_physical_safety_snapshot(self):
        for geometry in ('radial','sampled_spheres'):
            cycle=NavigationCycle(lambda:self.ros,wall_now=lambda:self.wall,
                                  robot_radius=.75,policy_static_clearance=.45,policy_static_geometry=geometry)
            cycle.activate(self.execution)
            snapshot=self.blocked()
            async def infer(encoded):
                self.assertAlmostEqual(encoded['lidar'][0][1],2.45,places=5)
                return [.2,.1,0.]
            async def safety(actual,preferred,limit):
                self.assertEqual(actual,snapshot)
                self.assertEqual(actual.raypoints[1],(2.,0.,1.))
                self.assertEqual(limit,.5)
                return preferred
            result=await cycle.compute(snapshot,infer,safety)
            self.assertEqual(result.observation_ns,snapshot.state_ns)
            self.assertEqual(cycle.radius,.75)
            self.assertEqual(cycle.safety_distance,.3)

    async def test_arrival_region_guide_retains_public_goal_and_safety(self):
        # Near a flat surface, exact goal has insufficient clearance but its
        # arrival ball reaches observed open space. No simulator truth involved.
        goal=(3.,0.,1.);rays=tuple((3.2,y,z) for y in np.linspace(-2,2,36) for z in [.8,1.,1.2,1.4])
        snapshot=replace(self.snapshot,raypoints=rays)
        execution=replace(self.execution,goal=goal,arrival_radius=.6)
        self.cycle.activate(execution)
        guide=self.cycle.select_planning_goal(snapshot,self.cycle.execution)
        self.assertLessEqual(np.linalg.norm(guide-goal),.54+1e-9)
        self.assertGreaterEqual(np.linalg.norm(np.asarray(rays)-guide,axis=1).min(),.7)
        self.assertEqual(self.cycle.execution.goal,goal)
        command=await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertEqual(self.safety_calls,1)
        self.assertEqual(command.execution.goal,goal)
        self.cycle.activate(replace(execution,arrival_radius=0.))
        np.testing.assert_equal(self.cycle.select_planning_goal(snapshot,self.cycle.execution),goal)

    async def test_guided_terminal_approach_uses_safety_and_preserves_public_goal(self):
        execution=replace(self.execution,arrival_radius=.6)
        snapshot=replace(self.snapshot,position=(2.,0.,.9),
            raypoints=tuple((3.2,y,z) for y in np.linspace(-2,2,36) for z in [.8,1.,1.2,1.4]))
        self.cycle.activate(execution)
        command=await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertEqual(command.route,'arrival')
        self.assertEqual(self.inference_calls,0)
        self.assertEqual(self.safety_calls,1)
        self.assertGreater(command.velocity[0],0.)
        self.assertGreater(command.velocity[2],0.)
        self.assertEqual(command.execution.goal,execution.goal)
        self.assertEqual(command.observation_ns,snapshot.state_ns)
        async def refuse(*args):raise Rejected('unsafe terminal approach')
        with self.assertRaisesRegex(Rejected,'unsafe terminal approach'):
            await self.cycle.compute(snapshot,self.infer,refuse)
        self.cycle.activate(replace(execution,revision=2))
        async def revoked(*args):
            self.cycle.revoke();return (.1,0.,0.)
        with self.assertRaisesRegex(Rejected,'revoked'):
            await self.cycle.compute(snapshot,self.infer,revoked)
        self.assertEqual(self.cycle.sequence,0)

    async def test_arrival_guide_is_stable_but_never_survives_new_execution(self):
        execution=replace(self.execution,arrival_radius=.6)
        snapshot=replace(self.snapshot,raypoints=tuple((3.2,y,z) for y in np.linspace(-2,2,36) for z in [.8,1.,1.2,1.4]))
        self.cycle.activate(execution)
        first=self.cycle.select_planning_goal(snapshot,execution)
        np.testing.assert_equal(self.cycle.select_planning_goal(self.snapshot,execution),first)
        async def failed(*args):raise Rejected('real safety failure')
        with self.assertRaisesRegex(Rejected,'real safety failure'):
            await self.cycle.compute(snapshot,self.infer,failed)
        self.assertEqual(self.cycle.sequence,0)
        self.cycle.activate(replace(execution,revision=2,goal=(0.,3.,1.)))
        self.assertIsNone(self.cycle.arrival_guide)

    async def test_arrival_guide_revalidates_against_new_observed_obstacles(self):
        execution=replace(self.execution,arrival_radius=.6)
        old_wall=tuple((3.2,y,z) for y in np.linspace(-2,2,36) for z in [.8,1.,1.2,1.4])
        self.cycle.activate(execution)
        guide=self.cycle.select_planning_goal(replace(self.snapshot,raypoints=old_wall),execution)
        # New observations occupy the previous guide. Keeping a cached guide
        # would aim at known occupied space even though safety prevents motion.
        updated=replace(self.snapshot,raypoints=old_wall+(tuple(guide),))
        self.cycle.select_planning_goal(updated,execution)
        if self.cycle.arrival_guide is not None:
            self.assertGreaterEqual(np.linalg.norm(np.asarray(updated.raypoints)-self.cycle.arrival_guide,axis=1).min(),.65)

    async def test_arrival_region_does_not_use_no_hit_endpoints_or_invent_feasibility(self):
        execution=replace(self.execution,arrival_radius=.6)
        self.cycle.activate(execution)
        np.testing.assert_equal(self.cycle.select_planning_goal(self.snapshot,execution),execution.goal)
        # Dense close returns surround every candidate; retain exact goal and
        # allow the unchanged safety service to refuse, never label it feasible.
        points=tuple((x,y,z) for x in np.linspace(2.4,3.6,9) for y in np.linspace(-.6,.6,9) for z in [.9,1.,1.1])
        np.testing.assert_equal(self.cycle.select_planning_goal(replace(self.snapshot,raypoints=points),execution),execution.goal)

    async def test_direct_still_requires_safety_and_preserves_source(self):
        command=await self.cycle.compute(self.snapshot,self.infer,self.safety)
        self.assertEqual(command.route,'direct');self.assertEqual(self.inference_calls,0)
        self.assertEqual(self.safety_calls,1);self.assertEqual(command.velocity,(.5,0.,0.))
        self.assertEqual(command.observation_ns,self.snapshot.state_ns)
        self.assertEqual(command.computed_ns,self.ros)

    async def test_static_and_dynamic_trigger_policy(self):
        for snapshot in [self.blocked(),replace(self.snapshot,obstacles=((1.,0.,1.,0.,0.,0.,.3,.3,.3),))]:
            command=await self.cycle.compute(snapshot,self.infer,self.safety)
            self.assertEqual(command.route,'policy')
        self.assertEqual(self.inference_calls,2);self.assertEqual(self.safety_calls,2)

    async def test_official_side_and_bottom_rays_do_not_trigger(self):
        # Exact upstream test considers h[:9]/h[-9:], vertical indices 1:.
        for index in [0,18*4+1]:
            rays=list(self.snapshot.raypoints);rays[index]=(1.,0.,1.)
            command=await self.cycle.compute(replace(self.snapshot,raypoints=tuple(rays)),self.infer,self.safety)
            self.assertEqual(command.route,'direct')

    async def test_cancel_during_inference_never_reaches_safety(self):
        async def late(encoded):
            self.cycle.revoke();return [.1,0.,0.]
        with self.assertRaisesRegex(Rejected,'revoked'):
            await self.cycle.compute(self.blocked(),late,self.safety)
        self.assertEqual(self.safety_calls,0);self.assertEqual(self.cycle.sequence,0)

    async def test_target_change_during_safety_never_commits(self):
        async def late(snapshot,preferred,limit):
            self.cycle.activate(replace(self.execution,revision=2,goal=(-3.,0.,1.),direction=(-1.,0.,0.)))
            return [.1,0.,0.]
        with self.assertRaisesRegex(Rejected,'superseded'):
            await self.cycle.compute(self.snapshot,self.infer,late)
        self.assertEqual(self.cycle.sequence,0)

    async def test_late_reply_and_source_expiry_rejected(self):
        async def late(encoded):
            self.advance(.16);return [.1,0.,0.]
        with self.assertRaisesRegex(Rejected,'deadline'):
            await self.cycle.compute(self.blocked(),late,self.safety)
        with self.assertRaisesRegex(Rejected,'stale'):
            await self.cycle.compute(replace(self.snapshot,state_ns=self.ros-210_000_000),self.infer,self.safety)

    async def test_expired_calculation_is_uncommitted_and_fresh_snapshot_can_recover(self):
        stamp=self.ros-190_000_000
        old=replace(self.snapshot,state_ns=stamp,lidar_ns=stamp,obstacles_ns=stamp)
        async def bounded_safety(*args):
            self.advance(.025)
            return (.1,0.,0.)
        with self.assertRaises(ObservationExpired):
            await self.cycle.compute(old,self.infer,bounded_safety)
        self.assertEqual(self.cycle.sequence,0)
        fresh=replace(self.snapshot,state_ns=self.ros,lidar_ns=self.ros,obstacles_ns=self.ros)
        command=await self.cycle.compute(fresh,self.infer,self.safety)
        self.assertEqual(command.sequence,1)
        self.assertEqual(command.observation_ns,self.ros)
        with self.assertRaises(Rejected) as error:
            await self.cycle.compute(replace(fresh,state_ns=self.ros+1),self.infer,self.safety)
        self.assertNotIsInstance(error.exception,ObservationExpired)

    async def test_clock_rollback_and_freeze(self):
        for freeze in [False,True]:
            self.setUp()
            async def late(encoded):
                if freeze:self.advance(.21,freeze=True)
                else:self.ros-=1
                return [.1,0.,0.]
            with self.assertRaisesRegex(Rejected,'clock'):
                await self.cycle.compute(self.blocked(),late,self.safety)
            self.assertIsNone(self.cycle.execution)

    async def test_failed_safety_never_falls_back(self):
        async def failed(*args):raise RuntimeError('INVALID_OR_INFEASIBLE')
        with self.assertRaisesRegex(RuntimeError,'INFEASIBLE'):
            await self.cycle.compute(self.snapshot,self.infer,failed)
        self.assertEqual(self.cycle.sequence,0)

    async def test_nonfinite_and_overspeed_rejected(self):
        for value in [[float('nan'),0,0],[.6,0,0],[0,0]]:
            async def bad(*args):return value
            with self.assertRaises(Rejected):
                await self.cycle.compute(self.snapshot,self.infer,bad)
        self.assertEqual(self.cycle.sequence,0)

    async def test_missing_detector_frame_skew_future(self):
        for snapshot in [replace(self.snapshot,detector_ready=False),replace(self.snapshot,frame='map'),
                         replace(self.snapshot,lidar_ns=self.ros-90_000_000),
                         replace(self.snapshot,obstacles_ns=self.ros+1)]:
            with self.assertRaises((Rejected,ValueError)):
                await self.cycle.compute(snapshot,self.infer,self.safety)
        self.assertEqual(self.safety_calls,0)

    async def test_concurrent_cycle_and_mutable_caller(self):
        entered=asyncio.Event();release=asyncio.Event()
        rays=[list(p) for p in self.blocked().raypoints]
        bounds=[-5.,-5.,-5.,5.,5.,5.];boxes=[[2.,2.,2.,3.,3.,3.]]
        snapshot=replace(self.snapshot,raypoints=rays,static_bounds=bounds,static_boxes=boxes)
        async def waiting(encoded):
            entered.set();await release.wait();return [.1,0.,0.]
        async def frozen_safety(captured,preferred,limit):
            self.assertEqual(captured.raypoints[1],(2.,0.,1.))
            self.assertEqual(captured.static_bounds,(-5.,-5.,-5.,5.,5.,5.))
            self.assertEqual(captured.static_boxes,((2.,2.,2.,3.,3.,3.),));return preferred
        task=asyncio.create_task(self.cycle.compute(snapshot,waiting,frozen_safety))
        await entered.wait();rays[1][0]=100.;bounds[0]=100.;boxes[0][0]=100.
        with self.assertRaisesRegex(Rejected,'in flight'):
            await self.cycle.compute(self.snapshot,self.infer,self.safety)
        release.set();command=await task
        self.assertEqual(command.sequence,1)

    async def test_exact_goal_requires_tool_stop(self):
        self.cycle.activate(replace(self.execution,goal=self.snapshot.position))
        with self.assertRaisesRegex(Rejected,'stop confirmation'):
            await self.cycle.compute(self.snapshot,self.infer,self.safety)
        self.assertEqual(self.safety_calls,0)


if __name__=='__main__':
    suite=unittest.defaultTestLoader.loadTestsFromTestCase(CycleTests)
    result=unittest.TextTestRunner(verbosity=2).run(suite)
    print(json.dumps({'scope':'native encoder + calculation lifecycle, injected transport; no GPU/DDS/flight',
                      'tests':result.testsRun,'passed':result.wasSuccessful()}))
    sys.exit(not result.wasSuccessful())
