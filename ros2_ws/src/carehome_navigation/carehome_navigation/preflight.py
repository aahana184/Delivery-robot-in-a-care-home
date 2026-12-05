"""Nonblocking planner/native certificates before reserving a navigation slot.

A state snapshot can narrow a survey; only a fresh complete path check can
release a candidate for dispatch. It never replaces execution admission.
"""
import math
from dataclasses import replace


class CandidatePreflight:
    def __init__(self,check,request,planner,plan_goal,wake,event):
        self.check,self.request,self.planner,self.plan_goal=check,request,planner,plan_goal
        self.wake,self.event=wake,event
        self.epoch=None;self.state_pending=None;self.last_state=None
        self.pending=None;self.rejected={};self.work=0;self.started=None
        self.stopping_allowance=None
        self.evidence_wait_since=None;self.evidence_retry_at=0.;self.check_path=None
        self.reassess_authority=False;self.planner_handle=None;self.unresolved_rejection=None

    def _watch(self,future):
        future.add_done_callback(lambda _done:self.wake())
        return future

    def _valid(self,state,now,max_age=.1):
        if not state.epoch:return False
        if self.epoch is None:self.epoch=state.epoch
        if self.epoch!=state.epoch:raise RuntimeError('transition authority restarted; allowance cannot be renewed')
        if state.valid and (not math.isfinite(state.remaining) or state.remaining<0 or
                (hasattr(state,'stopping_allowance') and
                 (not math.isfinite(state.stopping_allowance) or state.stopping_allowance<=0))):
            raise RuntimeError('LEDGER_INVALID: malformed authoritative distance/stopping state')
        if not state.valid:return False
        return (all(math.isfinite(v) for v in (state.stamp,state.odom_stamp,state.remaining))
                and (not hasattr(state,'stopping_allowance') or math.isfinite(state.stopping_allowance) and state.stopping_allowance>0)
                and state.remaining>=0 and -.1<=now-state.stamp<=max_age
                and -.1<=now-state.odom_stamp<=max_age)

    def _wait_evidence(self,steady,reason):
        # Steady time bounds a paused/reset ROS clock as well. A failed query
        # invalidates previous hints; no cached positive may bridge this gap.
        self.last_state=None
        if self.evidence_wait_since is None:
            self.evidence_wait_since=steady
            self.event('preflight_evidence_wait',{'reason':reason,'bound_s':5.})
        if steady-self.evidence_wait_since>=5.:
            raise RuntimeError('native evidence unavailable for 5 steady seconds: '+reason)
        self.evidence_retry_at=steady+.1

    def _evidence_result(self,state,now,steady,max_age,*,resolve=True):
        if self._valid(state,now,max_age):
            if resolve and self.evidence_wait_since is not None:
                self.event('preflight_evidence_recovered',{'wait_s':steady-self.evidence_wait_since,
                    'remaining':state.remaining,'epoch':state.epoch,'episode':state.episode})
            if resolve:self.evidence_wait_since=None
            return True
        if state.valid or state.reason.startswith('EVIDENCE_UNAVAILABLE:'):
            self._wait_evidence(steady,state.reason or 'response certificate expired')
            return False
        raise RuntimeError('invalid authoritative transition state: '+state.reason)

    def state(self,now,steady):
        # Survey hint only; execution still requires a fresh full certificate.
        if self.evidence_wait_since is not None and steady-self.evidence_wait_since>=5.:
            raise RuntimeError('native evidence unavailable for 5 steady seconds')
        if self.state_pending is not None:
            future,sent=self.state_pending
            if future.done():
                self.state_pending=None
                state=future.result()
                if self._evidence_result(state,now,steady,1.,
                        resolve=not(self.pending and self.pending[2]=='evidence')):
                    self.last_state=state
                    self.stopping_allowance=getattr(state,'stopping_allowance',None)
            elif steady-sent>1.:
                # Retain the sole outstanding request: removing its future
                # would not cancel server work and could enqueue duplicates.
                self._wait_evidence(steady,'transition state query timed out')
        if self.last_state is not None and self._valid(self.last_state,now,1.):return self.last_state
        if self.state_pending is None and steady>=self.evidence_retry_at:
            if self.check.service_is_ready():
                self.state_pending=(self._watch(self.check.call_async(self.request())),steady)
            else:self._wait_evidence(steady,'transition state service unavailable')
        return None

    def _defer_candidate(self,goal,key,reason):
        self.rejected[key]=reason
        if key[-1] is None:self.unresolved_rejection=(key,reason)
        self.last_state=None;self.reassess_authority=True
        self.event('candidate_preflight',{'accepted':False,'pose_key':goal.pose_key,
            'reason':reason,'work':self.work})

    def _settle_discarded(self,goal,key,phase,future,sent,steady):
        # A timed-out service future is not cancellable server work. Keep ONE
        # until settled, but never inspect its certificate for authorization.
        if steady-sent>=5.:
            raise RuntimeError('timed-out candidate '+phase[6:]+
                ' work did not settle within bound; continued assessment impossible')
        if not future.done():return False
        value=future.result()
        if phase=='drain_goal' and value.accepted:
            self.planner_handle=value
            result=self._watch(value.get_result_async())
            value.cancel_goal_async()  # acknowledgement is not work settlement
            self.pending=(goal,key,'drain_plan',result,sent)
            return False
        if phase=='drain_plan' and value.status not in (4,5,6):
            raise RuntimeError('discarded planner result not terminal; continued assessment impossible')
        self.pending=None
        self.event('candidate_work_settled',{'pose_key':goal.pose_key,'discarded':True})
        return True

    def filter(self,view,context,policy,now,steady,*,policy_now=None):
        if policy_now is None:policy_now=now
        if self.pending is not None:
            goal,key,phase,future,sent=self.pending
            if phase.startswith('drain_'):
                self._settle_discarded(goal,key,phase,future,sent,steady)
                return None
            identity=lambda g:(g.x,g.y,g.yaw,g.evidence,g.start_evidence)
            if (key[0]!=context or getattr(view,'blocked_start','') or
                    not any(identity(g)==identity(goal) for g in view.goals)):
                self._defer_candidate(goal,key,'superseded candidate check')
                if phase=='evidence':self.pending=None
                else:
                    if phase=='plan':self.planner_handle.cancel_goal_async()
                    self.pending=(goal,key,'drain_'+phase,future,steady)
                    return None
        if getattr(view,'blocked_start',''):return replace(view,goals=())
        if self.pending is None and self.last_state is not None and not self.last_state.accepted and self._valid(self.last_state,now,1.):
            return replace(view,goals=(),blocked_start=self.last_state.reason)
        if self.pending is not None:
            goal,key,phase,future,sent=self.pending
            if phase=='evidence':
                state=self.state(now,steady)
                if state is None:return None
                self.pending=(goal,key,'check',self._watch(self.check.call_async(self.request(self.check_path))),steady)
                return None
            if steady-sent>5.:
                self._defer_candidate(goal,key,'candidate '+phase+' check timed out')
                if phase=='plan':self.planner_handle.cancel_goal_async()
                self.pending=(goal,key,'drain_'+phase,future,steady)
                return None
            if not future.done():return None
            value=future.result()
            if phase=='goal':
                if value.accepted:
                    self.planner_handle=value
                    self.pending=(goal,key,'plan',self._watch(value.get_result_async()),steady);return None
                reason='planner rejected preflight'
            elif phase=='plan':
                if value.status==4 and value.result.error_code==0 and value.result.path.poses:
                    self.check_path=value.result.path
                    self.pending=(goal,key,'check',self._watch(self.check.call_async(self.request(self.check_path))),steady);return None
                reason='preflight planner has no path'
            else:
                # Negative/candidate-expired results cannot authorize motion.
                # They may reject this old context without a fresh certificate;
                # refreshing authority is mandatory before trying alternatives.
                current=self._valid(value,now)
                candidate_failure=(value.valid and (not value.accepted or not current))
                if candidate_failure and current:
                    self._evidence_result(value,now,steady,.1)
                if candidate_failure and value.reason.startswith('BLOCKED_START:') and current:
                    self.pending=None;self.last_state=value
                    return replace(view,goals=(),blocked_start=value.reason)
                if candidate_failure:
                    self.stopping_allowance=getattr(value,'stopping_allowance',self.stopping_allowance)
                    key=(context,goal.pose_key,goal.evidence,goal.start_evidence,self.stopping_allowance)
                    reason=value.reason or 'candidate certificate expired'
                    self.pending=None;self._defer_candidate(goal,key,reason)
                    return None
                if not self._evidence_result(value,now,steady,.1):
                    self.pending=(goal,key,'evidence',None,steady)
                    return None
                if self._valid(value,now):
                    self.stopping_allowance=getattr(value,'stopping_allowance',self.stopping_allowance)
                    key=(context,goal.pose_key,goal.evidence,goal.start_evidence,self.stopping_allowance)
                if self._valid(value,now) and value.accepted and value.path.poses:
                    self.pending=None
                    self.event('candidate_preflight',{'accepted':True,'pose_key':goal.pose_key,'remaining':value.remaining,'epoch':value.epoch,'episode':value.episode,'work':self.work})
                    return replace(view,goals=(goal,))
                reason=value.reason or 'stale preflight certificate'
                if self._valid(value,now) and reason.startswith('BLOCKED_START:'):
                    self.pending=None;self.last_state=value
                    self.event('candidate_start_blocked',{'reason':reason,'remaining':value.remaining,'epoch':value.epoch,'episode':value.episode,'work':self.work})
                    return replace(view,goals=(),blocked_start=reason)
            self.pending=None;self.rejected[key]=reason
            self.event('candidate_preflight',{'accepted':False,'pose_key':goal.pose_key,'reason':reason,'work':self.work})
        if self.reassess_authority:
            state=self.state(now,steady)
            if state is None:return None
            self.reassess_authority=False
            if self.unresolved_rejection is not None:
                key,reason=self.unresolved_rejection
                self.rejected[(*key[:-1],self.stopping_allowance)]=reason
                self.unresolved_rejection=None
            if not state.accepted:return replace(view,goals=(),blocked_start=state.reason)
        # Negative-only memo, scoped to observed geometry/start context. A stamp
        # alone cannot reopen it. Positive checks are never cached or reused.
        # Narrow goals wait while a wide goal is open and not rejected here.
        memo=lambda goal:(context,goal.pose_key,goal.evidence,goal.start_evidence,self.stopping_allowance)
        skip=lambda goal:memo(goal) in self.rejected
        for goal in policy.admissible(view.goals,skip=skip):
            key=memo(goal)
            if not policy.can_attempt(goal,policy_now) or key in self.rejected:continue
            if self.work>=policy.work_limit:raise RuntimeError('finite candidate preflight work budget exhausted')
            if not self.planner.server_is_ready() or not self.check.service_is_ready():return None
            self.work+=1
            self.pending=(goal,key,'goal',self._watch(self.planner.send_goal_async(self.plan_goal(goal))),steady)
            return None
        # Nothing to try now. Say whether room goals were held for a cooling corridor
        # goal, so choose() waits instead of running down its PARTIAL window.
        held=any(g.narrow for g in view.goals) and policy.holding(view.goals,skip=skip)
        return replace(view,goals=(),held=held)
