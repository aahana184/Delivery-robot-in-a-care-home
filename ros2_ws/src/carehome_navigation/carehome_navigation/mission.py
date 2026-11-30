"""Exclusive navigation handover decisions. Terminal quiescence is mandatory."""


class MissionController:
    def __init__(self):
        self.phase = 'WAITING'
        self.outcome = ''
        self.reason = ''
        self._stopping = False
        self._grant_pending = False
        self._granted = False

    def stop(self, reason):
        self._stopping = True
        self.reason = reason
        if not self.outcome:
            self.outcome = 'STOPPED'

    def exploration_finished(self, outcome):
        if self.phase != 'EXPLORING':
            return
        if outcome not in ('COMPLETE', 'READY_FOR_DELIVERY_WITH_RESIDUALS', 'PARTIAL', 'TIMEOUT', 'FAILED'):
            raise ValueError('invalid exploration outcome')
        self.outcome = outcome
        self.phase = 'DRAINING_EXPLORATION'
        self.reason = 'exploration '+outcome.lower()
        if outcome not in ('COMPLETE', 'READY_FOR_DELIVERY_WITH_RESIDUALS'):
            self._stopping = True

    def grant_response(self, accepted):
        self._grant_pending = False
        if accepted:
            self._granted = True
            self.phase = 'DELIVERING'
        else:
            self.stop('delivery readiness grant rejected')

    def withdraw_unsent_grant(self, reason):
        """Caller must establish no service request is in flight."""
        if self.phase == 'GRANTING' and not self._granted:
            self._grant_pending = False
            self.stop(reason)

    def step(self, *, healthy, exploration_quiescent, delivery_ready,
             delivery_quiescent, destinations_valid):
        if self.phase == 'STOPPED':
            return ()
        if self.phase != 'WAITING' and not healthy:
            self.stop('required navigation/localisation health lost')
        if self.phase == 'DELIVERING' and (not destinations_valid or not delivery_ready):
            self.stop('delivery readiness or destination validation lost')
        if self._stopping:
            self.phase = 'STOPPING'
            if not exploration_quiescent:
                return ('STOP_EXPLORATION',)
            if self._grant_pending:
                return ()  # a timed-out grant can still arrive; reconcile before release
            if delivery_ready or not delivery_quiescent:
                return ('REVOKE_DELIVERY',)
            self.phase = 'STOPPED'
            return ()
        if self.phase == 'WAITING':
            if delivery_ready:
                self.stop('delivery already owns navigation before exploration')
                return ('REVOKE_DELIVERY',)
            if healthy and delivery_quiescent:
                self.phase = 'EXPLORING'
                return ('START_EXPLORATION',)
        elif self.phase == 'DRAINING_EXPLORATION':
            if not exploration_quiescent:
                return ('STOP_EXPLORATION',)
            self.phase = 'WAITING_DESTINATIONS'
        if self.phase == 'WAITING_DESTINATIONS' and healthy and destinations_valid:
            if exploration_quiescent and delivery_quiescent and not delivery_ready:
                self.phase = 'GRANTING'
                self._grant_pending = True
                return ('GRANT_DELIVERY',)
        return ()
