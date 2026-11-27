"""State transitions, independent of ROS and vehicle control."""


class InteractionStateMachine:
    NORMAL = 0
    SLOW = 1
    STOPPED = 2

    def __init__(self):
        self.state = self.NORMAL
        self._enter_station = False

    def handle_event(self, event, active):
        """Process one event and return the current integer state.

        Station entry uses a rising edge. Other true messages are individual
        events; events that do not apply to the current state are discarded.
        """
        if event == 'enter_station':
            was_enter_station = self._enter_station
            self._enter_station = active
            if self.state == self.NORMAL and active and not was_enter_station:
                self.state = self.SLOW
            elif self.state == self.SLOW and not active:
                self.state = self.NORMAL
        elif active:
            if event in ('voice_stop', 'pose_stop') and self.state == self.SLOW:
                self.state = self.STOPPED
            elif event == 'voice_go' and self.state == self.STOPPED:
                self.state = self.NORMAL

        return self.state
