import unittest

from interaction_state_machine.core import InteractionStateMachine


class StateMachineTest(unittest.TestCase):
    def setUp(self):
        self.machine = InteractionStateMachine()

    def enter(self):
        self.assertEqual(self.machine.handle_event('enter_station', True), 1)

    def test_initial_state(self):
        self.assertEqual(self.machine.state, 0)

    def test_station_entry_and_exit(self):
        self.enter()
        self.assertEqual(self.machine.handle_event('enter_station', True), 1)
        self.assertEqual(self.machine.handle_event('enter_station', False), 0)
        self.enter()

    def test_each_stop_event_stops_only_in_state_one(self):
        for event in ('voice_stop', 'pose_stop'):
            with self.subTest(event=event):
                self.machine = InteractionStateMachine()
                self.assertEqual(self.machine.handle_event(event, True), 0)
                self.enter()
                self.assertEqual(self.machine.handle_event(event, False), 1)
                self.assertEqual(self.machine.handle_event(event, True), 2)
                self.assertEqual(self.machine.handle_event(event, True), 2)

    def test_stop_events_are_not_saved_for_later(self):
        self.machine.handle_event('voice_stop', True)
        self.machine.handle_event('pose_stop', True)
        self.enter()
        self.assertEqual(self.machine.state, 1)

    def test_go_events_are_not_saved_for_later(self):
        self.assertEqual(self.machine.handle_event('voice_go', True), 0)
        self.enter()
        self.assertEqual(self.machine.handle_event('voice_go', True), 1)
        self.assertEqual(self.machine.handle_event('voice_stop', True), 2)

    def test_stopped_state_requires_a_true_go_event(self):
        self.enter()
        self.machine.handle_event('voice_stop', True)
        for event, active in (
                ('enter_station', False), ('enter_station', True),
                ('voice_go', False), ('voice_stop', False),
                ('pose_stop', True)):
            self.assertEqual(self.machine.handle_event(event, active), 2)
        self.assertEqual(self.machine.handle_event('voice_go', True), 0)

    def test_go_with_station_still_true_requires_a_new_entry(self):
        self.enter()
        self.machine.handle_event('pose_stop', True)
        self.assertEqual(self.machine.handle_event('voice_go', True), 0)
        for _ in range(3):
            self.assertEqual(self.machine.handle_event('enter_station', True), 0)
        self.assertEqual(self.machine.handle_event('enter_station', False), 0)
        self.enter()

    def test_station_updates_are_remembered_while_stopped(self):
        self.enter()
        self.machine.handle_event('voice_stop', True)
        self.assertEqual(self.machine.handle_event('enter_station', False), 2)
        self.assertEqual(self.machine.handle_event('voice_go', True), 0)
        self.enter()

    def test_entry_while_stopped_is_not_replayed_after_go(self):
        self.enter()
        self.machine.handle_event('voice_stop', True)
        self.machine.handle_event('enter_station', False)
        self.assertEqual(self.machine.handle_event('enter_station', True), 2)
        self.assertEqual(self.machine.handle_event('voice_go', True), 0)
        self.assertEqual(self.machine.handle_event('enter_station', True), 0)

    def test_false_command_events_do_not_change_any_state(self):
        for expected_state in (0, 1, 2):
            for event in ('voice_stop', 'pose_stop', 'voice_go'):
                self.assertEqual(
                    self.machine.handle_event(event, False), expected_state)
            if expected_state == 0:
                self.enter()
            elif expected_state == 1:
                self.machine.handle_event('pose_stop', True)


if __name__ == '__main__':
    unittest.main()
