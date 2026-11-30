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

    def _watch(self,future):
        future.add_done_callback(lambda _done:self.wake())
        return future

    def _valid(self,state,now,max_age=.1):
        if not state.valid or not state.epoch:return False
        if self.epoch is None:self.epoch=state.epoch
        if self.epoch!=state.epoch:raise RuntimeError('transition authority restarted; allowance cannot be renewed')
        return (all(math.isfinite(v) for v in (state.stamp,state.odom_stamp,state.remaining))
                and (not hasattr(state,'stopping_allowance') or math.isfinite(state.stopping_allowance) and state.stopping_allowance>0)
                and state.remaining>=0 and -.1<=now-state.stamp<=max_age
                and -.1<=now-state.odom_stamp<=max_age)

    def state(self,now,steady):
        # Survey hint only. It cannot authorize dispatch; the full native check
        # below must return fresh odometry and current grids after planning.
        if self.state_pending is not None:
            future,sent=self.state_pending
            if future.done():
                self.state_pending=None
                state=future.result()
                if self._valid(state,now,1.):
                    self.last_state=state
                    self.stopping_allowance=getattr(state,'stopping_allowance',None)
                else:raise RuntimeError('invalid authoritative transition state: '+state.reason)
            elif steady-sent>1.:
                self.check.remove_pending_request(future);self.state_pending=None
                raise RuntimeError('transition state query timed out')
        if self.last_state is not None and self._valid(self.last_state,now,1.):return self.last_state
        if self.state_pending is None and self.check.service_is_ready():
            self.state_pending=(self._watch(self.check.call_async(self.request())),steady)
        return None

    def filter(self,view,context,policy,now,steady,*,policy_now=None):
        if policy_now is None:policy_now=now
        if getattr(view,'blocked_start',''):return replace(view,goals=())
        if self.pending is None and self.last_state is not None and not self.last_state.accepted and self._valid(self.last_state,now,1.):
            return replace(view,goals=(),blocked_start=self.last_state.reason)
        if self.pending is not None:
            goal,key,phase,future,sent=self.pending
            if steady-sent>5.:
                raise RuntimeError('bounded candidate preflight timed out')
            if not future.done():return None
            value=future.result()
            if phase=='goal':
                if value.accepted:
                    self.pending=(goal,key,'plan',self._watch(value.get_result_async()),steady);return None
                reason='planner rejected preflight'
            elif phase=='plan':
                if value.status==4 and value.result.error_code==0 and value.result.path.poses:
                    self.pending=(goal,key,'check',self._watch(self.check.call_async(self.request(value.result.path))),steady);return None
                reason='preflight planner has no path'
            else:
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
        # Negative-only memo, scoped to observed geometry/start context. A stamp
        # alone cannot reopen it. Positive checks are never cached or reused.
        for goal in policy.ranked_goals(view.goals):
            key=(context,goal.pose_key,goal.evidence,goal.start_evidence,self.stopping_allowance)
            if not policy.can_attempt(goal,policy_now) or key in self.rejected:continue
            if self.work>=policy.work_limit:raise RuntimeError('finite candidate preflight work budget exhausted')
            if not self.planner.server_is_ready() or not self.check.service_is_ready():return None
            self.work+=1
            self.pending=(goal,key,'goal',self._watch(self.planner.send_goal_async(self.plan_goal(goal))),steady)
            return None
        return replace(view,goals=())
