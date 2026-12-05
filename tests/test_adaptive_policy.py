"""Deterministic policy tests; the original scheduler tests retain baseline coverage."""
import unittest
from task_manager import (TaskManager, DeliveryRequest, PathCost, CostStatus,
                          NavigationOutcome as Outcome, RequestState as State)
from task_manager.policy import (PolicyConfig, BlockageObservation, BlockageStatus,
                                 FailureReason)
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts


class AdaptivePolicyTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.nav = MockNavigation()
        self.costs = MockPathCosts()
        self.manager = TaskManager(self.nav, self.costs, clock=self.clock, run_id='run',
                                   policy=PolicyConfig())
        self.manager.set_readiness(True, 'grant')
        self.observation = 0

    def add(self, name='urgent', priority=3, cost=None):
        self.manager.add(DeliveryRequest(name, name, priority, self.clock()))
        if cost is not None:
            self.costs.costs[name] = PathCost(CostStatus.KNOWN, cost)

    def start(self):
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        return attempt

    def observe(self, status=BlockageStatus.BLOCKED, attempt=None, **changes):
        a = attempt or self.manager.active
        self.observation += 1
        fields = dict(run_id='run', attempt_id=a.attempt_id, destination_id=a.destination_id,
                      ownership_id=a.ownership_id, observation_id=str(self.observation),
                      timestamp=self.clock(), valid_until=self.clock()+60, status=status)
        fields.update(changes)
        return self.manager.on_blockage(BlockageObservation(**fields))

    def result(self, attempt=None, outcome=Outcome.SUCCEEDED, **kwargs):
        return self.manager.on_result((attempt or self.manager.active).attempt_id,outcome,**kwargs)

    def postpone(self):
        self.observe()
        self.clock.advance(20)
        self.manager.tick()
        attempt = self.manager.active
        self.result(outcome=Outcome.CANCELLED)
        return attempt

    def events(self, name):
        return [e for e in self.manager.events if e['event_type']==name]

    def test_blockage_clears_before_threshold_without_reordering(self):
        self.add(); self.add('low',1)
        a=self.start(); self.observe()
        self.clock.advance(19)
        self.observe(BlockageStatus.CLEAR)
        self.clock.advance(25); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])
        self.assertEqual(self.manager.active,a)
        self.result(); self.assertEqual(self.start().request_id,'low')

    def test_progress_restarts_continuous_blockage_timer(self):
        self.add(); a=self.start(); self.observe()
        self.clock.advance(19); self.observe(BlockageStatus.PROGRESS)
        self.clock.advance(1); self.observe()
        self.clock.advance(19.99); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])
        self.clock.value=40; self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[a.attempt_id])

    def test_persistent_blockage_holds_slot_until_terminal_cancellation(self):
        self.add(); self.add('other',2); a=self.start(); self.observe()
        self.clock.advance(20); self.manager.tick()
        self.assertEqual(self.manager.state_of('urgent'),State.CANCELLING)
        self.manager.on_cancel_response(a.attempt_id,True)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(len(self.nav.submitted),1)
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.POSTPONED)
        self.assertEqual(self.start().request_id,'other')
        self.assertTrue(self.events('cancellation_confirmed'))

    def test_success_during_cancellation_delivers_once(self):
        self.add(); a=self.start(); self.observe()
        self.clock.advance(20); self.manager.tick(); self.result()
        self.assertEqual(self.manager.state_of('urgent'),State.DELIVERED)
        self.assertFalse(self.result(a,Outcome.CANCELLED))
        self.clock.advance(30); self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.attempts_of('urgent'),1)

    def test_stale_and_wrong_run_grant_destination_observations_are_ignored(self):
        self.add(); a=self.start()
        for changes in ({'run_id':'old'},{'ownership_id':'old'},
                        {'destination_id':'old'},{'attempt_id':'old'},
                        {'timestamp':1},{'valid_until':0}):
            self.assertFalse(self.observe(**changes))
        self.observe(); self.clock.advance(1)
        self.assertFalse(self.observe(timestamp=0))
        self.assertFalse(self.observe(observation_id='7'))  # duplicate of first valid sample
        self.result(); self.assertFalse(self.observe(attempt=a))

    def test_expired_evidence_and_unknown_break_continuity(self):
        self.add(); self.start(); self.observe(valid_until=10)
        self.clock.advance(20); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])
        self.observe(); self.clock.advance(19); self.observe(BlockageStatus.UNKNOWN)
        self.clock.advance(2); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])

    def test_cooldown_boundary_restores_urgent_priority_after_other_delivery(self):
        self.add(); self.add('other',2); self.add('low',1)
        self.start(); self.postpone()
        a=self.start(); self.assertEqual(a.request_id,'other')
        self.clock.advance(19.99); self.manager.tick()
        self.assertEqual(self.manager.active,a)  # never preempt an active delivery
        self.clock.value=40; self.result()
        self.assertEqual(self.start().request_id,'urgent')
        self.result(); self.assertEqual(self.start().request_id,'low')

    def test_cooldown_does_not_dispatch_early(self):
        self.add(); self.start(); self.postpone()
        self.clock.advance(19.99); self.assertIsNone(self.manager.dispatch())
        self.clock.value=40; self.assertEqual(self.start().request_id,'urgent')

    def test_retry_budget_counts_only_distinct_submissions(self):
        self.add()
        for number in (1,2,3):
            a=self.start()
            self.assertEqual(self.manager.attempts_of('urgent'),number)
            self.manager.on_goal_response(a.attempt_id,True)
            for _ in range(5):
                self.manager.on_feedback(a.attempt_id,{'distance_remaining':1})
            self.postpone()
            self.assertFalse(self.result(a,Outcome.CANCELLED))
            self.clock.advance(20)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(len(self.events('staff_alert')),1)
        self.assertEqual(len(self.nav.submitted),3)
        self.assertEqual(self.events('staff_alert')[0]['details']['reason'],'attempt_budget_exhausted')

    def test_only_explicit_retryable_failures_are_retried(self):
        self.add(); self.start()
        self.result(outcome=Outcome.FAILED, failure=FailureReason.NO_PATH)
        self.assertEqual(self.manager.state_of('urgent'),State.POSTPONED)
        self.clock.advance(20); self.start()
        self.result(outcome=Outcome.FAILED, failure=FailureReason.INVALID_GOAL)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.assertEqual(len(self.events('staff_alert')),1)

    def test_unknown_failure_and_goal_rejection_are_terminal(self):
        self.add(); self.start(); self.result(outcome=Outcome.FAILED)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.add('reject'); a=self.manager.dispatch()
        self.manager.on_goal_response(a.attempt_id,False)
        self.assertEqual(self.manager.state_of('reject'),State.REJECTED)
        self.clock.advance(20); self.assertIsNone(self.manager.dispatch())

    def test_all_unavailable_waits_without_repeated_queries_or_events(self):
        self.add(); self.add('other')
        self.costs.costs={x:PathCost(CostStatus.UNAVAILABLE) for x in ('urgent','other')}
        calls=[]; original=self.costs.get_cost
        self.costs.get_cost=lambda destination: (calls.append(destination),original(destination))[1]
        for _ in range(100): self.manager.dispatch()
        self.assertEqual(len(calls),2)
        self.assertEqual(len(self.events('waiting_started')),1)
        self.assertEqual(self.nav.submitted,[])
        self.clock.advance(20); self.manager.dispatch()
        self.assertEqual(len(calls),4)
        self.assertEqual(len(self.events('waiting_started')),1)
        self.clock.advance(self.manager.policy.request_timeout_s - 20); self.manager.tick()
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.assertEqual(self.manager.state_of('other'),State.FAILED)
        self.assertEqual(self.manager.attempts_of('urgent'),0)
        self.assertEqual(len(self.events('staff_alert')),2)
        for _ in range(100): self.manager.dispatch()
        self.assertEqual(len(self.events('staff_alert')),2)

    def test_timeout_is_from_admission_and_applies_without_readiness(self):
        self.clock.advance(50)
        self.manager.add(DeliveryRequest('old','old',3,0))
        self.manager.set_readiness(False)
        self.clock.advance(self.manager.policy.request_timeout_s - .01); self.manager.tick()
        self.assertEqual(self.manager.state_of('old'),State.PENDING)
        self.clock.advance(.01); self.manager.tick()
        self.assertEqual(self.manager.state_of('old'),State.FAILED)

    def test_timeout_active_retains_slot_and_failure_waits_for_terminal(self):
        self.add(); self.add('other',2); a=self.start()
        self.clock.advance(self.manager.policy.request_timeout_s); self.manager.tick()
        self.assertEqual(self.manager.state_of('urgent'),State.CANCELLING)
        self.manager.on_cancel_response(a.attempt_id,True)
        self.assertEqual(self.manager.active,a)
        self.assertIsNone(self.manager.dispatch())
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.assertIsNone(self.manager.active)
        self.assertEqual(len([e for e in self.events('staff_alert') if e['request_id']=='urgent']),1)

    def test_timeout_before_goal_acceptance_cancels_late_handle(self):
        self.add(); a=self.manager.dispatch()
        self.clock.advance(self.manager.policy.request_timeout_s); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])
        self.manager.on_goal_response(a.attempt_id,True)
        self.assertEqual(self.nav.cancel_requested,[a.attempt_id])
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)

    def test_lost_or_rejected_cancel_retains_reservation_and_alerts_once(self):
        self.add(); a=self.start(); self.observe()
        self.clock.advance(20); self.manager.tick()
        for _ in range(4):
            self.manager.on_cancel_response(a.attempt_id,False)
            self.manager.on_transport_error(a.attempt_id,'cancel','timeout')
            self.manager.dispatch()
        self.assertEqual(self.manager.active,a)
        self.assertEqual(len(self.nav.submitted),1)
        self.assertEqual(len(self.events('staff_alert')),2)  # one per transport/rejection cause

    def test_urgent_arrival_does_not_preempt_active_goal(self):
        self.add('low',1); a=self.start(); self.add('urgent',3)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.active,a)
        self.result(); self.assertEqual(self.start().request_id,'urgent')

    def test_readiness_loss_during_waiting_and_policy_cancellation(self):
        self.add(); a=self.start(); self.observe()
        self.clock.advance(20); self.manager.tick(); self.manager.set_readiness(False)
        with self.assertRaises(ValueError): self.manager.set_readiness(True,'new')
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.POSTPONED)
        self.clock.advance(20); self.assertIsNone(self.manager.dispatch())
        self.manager.set_readiness(True,'new')
        self.assertEqual(self.start().ownership_id,'new')
        self.assertFalse(self.observe(attempt=a))

    def test_readiness_loss_on_an_active_goal_postpones_it_for_the_next_grant(self):
        self.add(); a=self.start()
        self.manager.set_readiness(False)
        self.assertEqual(self.nav.cancel_requested,[a.attempt_id])
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.POSTPONED)
        self.clock.advance(20); self.manager.set_readiness(True,'new')
        b=self.start()
        self.assertEqual((b.request_id,b.ownership_id),('urgent','new'))
        self.assertEqual(self.manager.attempts_of('urgent'),2)

    def test_readiness_loss_on_the_last_attempt_uses_up_the_budget(self):
        # docs/interfaces.md: the cancelled attempt still counts.
        self.add()
        for _ in range(2):
            self.start(); self.result(outcome=Outcome.FAILED, failure=FailureReason.NO_PATH)
            self.clock.advance(20)
        self.start(); self.manager.set_readiness(False)
        self.result(outcome=Outcome.CANCELLED)
        self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
        self.assertEqual(len(self.events('staff_alert')),1)

    def test_explicit_cancel_of_postponed_request_prevents_retry(self):
        self.add(); self.start(); self.postpone()
        self.assertTrue(self.manager.cancel('urgent'))
        self.clock.advance(20); self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.state_of('urgent'),State.CANCELLED)

    def test_uncertain_submission_consumes_one_attempt_and_keeps_slot(self):
        self.add()
        self.nav.submit=lambda a: (_ for _ in ()).throw(RuntimeError('uncertain'))
        a=self.manager.dispatch()
        self.clock.advance(100); self.manager.tick()
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.attempts_of('urgent'),1)
        self.manager.on_goal_response(a.attempt_id,True); self.result()
        self.assertEqual(self.manager.state_of('urgent'),State.DELIVERED)

    def test_unknown_cost_is_eligible_and_unavailable_is_not(self):
        self.add('unknown',3); self.add('no_path',3)
        self.costs.costs['no_path']=PathCost(CostStatus.UNAVAILABLE)
        self.assertEqual(self.start().request_id,'unknown')

    def test_user_cancel_never_retries_a_racing_retryable_failure(self):
        for persistent in (False, True):
            with self.subTest(persistent=persistent):
                self.setUp()
                self.add(); self.start()
                if persistent:
                    self.observe(); self.clock.advance(20); self.manager.tick()
                self.manager.cancel('urgent')
                self.result(outcome=Outcome.FAILED, failure=FailureReason.NO_PATH)
                self.assertEqual(self.manager.state_of('urgent'),State.FAILED)
                self.clock.advance(20)
                self.assertIsNone(self.manager.dispatch())
                self.assertEqual(len(self.nav.submitted),1)

    def test_gap_in_expired_blockage_samples_restarts_grace(self):
        self.add(); self.start(); self.observe(valid_until=10)
        self.clock.advance(12); self.observe()
        self.clock.advance(8); self.manager.tick()
        self.assertEqual(self.nav.cancel_requested,[])
        self.clock.advance(12); self.manager.tick()
        self.assertEqual(len(self.nav.cancel_requested),1)

    def test_clock_reset_preserves_active_reservation_in_adaptive_mode(self):
        self.add(); attempt=self.start()
        self.clock.advance(1); self.manager.tick()
        self.clock.value=0
        with self.assertRaises(ValueError): self.manager.tick()
        self.clock.value=100
        with self.assertRaises(ValueError): self.result()
        self.assertEqual(self.manager.active,attempt)
        self.assertEqual(len(self.nav.submitted),1)

    def test_policy_configuration_is_validated_and_recorded(self):
        for fields in ({'blockage_threshold_s':0},{'retry_cooldown_s':-1},
                       {'request_timeout_s':float('nan')},{'max_attempts':True},
                       {'max_attempts':0},{'mode':'other'}):
            with self.subTest(fields=fields), self.assertRaises(ValueError): PolicyConfig(**fields)
        config=self.events('run_started')[0]['details']['policy_config']
        self.assertEqual(config['max_attempts'],3)
        self.assertEqual(config['request_timeout_s'],300)

class TerminalRetryBoundaryTests(unittest.TestCase):
    def test_removed_obstacle_and_duplicate_request_cannot_restart_exhausted_request(self):
        clock=ManualClock()
        nav=MockNavigation()
        costs=MockPathCosts({'room':PathCost(CostStatus.KNOWN,1)})
        manager=TaskManager(nav,costs,clock=clock,run_id='terminal-test',
                            policy=PolicyConfig(max_attempts=1))
        manager.set_readiness(True,'grant')
        request=DeliveryRequest('request','room',3,0)
        manager.add(request);attempt=manager.dispatch()
        manager.on_goal_response(attempt.attempt_id,True)
        manager.on_result(attempt.attempt_id,Outcome.FAILED,failure=FailureReason.BLOCKED)
        self.assertEqual(manager.state_of('request'),State.FAILED)
        clock.advance(60)
        manager.set_readiness(True,'renewed-grant')
        self.assertFalse(manager.add(request))
        for _ in range(4):
            clock.advance(20)
            self.assertIsNone(manager.dispatch())
        self.assertEqual(manager.attempts_of('request'),1)
        self.assertEqual(len(nav.submitted),1)
        self.assertEqual(manager.state_of('request'),State.FAILED)
