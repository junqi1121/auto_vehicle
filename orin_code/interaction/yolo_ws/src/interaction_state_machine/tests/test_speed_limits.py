import itertools
import unittest

from interaction_state_machine.speed_limits import SpeedLimitArbiter


class SpeedLimitTest(unittest.TestCase):
    def test_waits_for_both_inputs_in_either_order(self):
        for first in ('collision', 'interaction'):
            with self.subTest(first=first):
                arbiter = SpeedLimitArbiter()
                self.assertEqual(arbiter.limit, 0.0)
                if first == 'collision':
                    arbiter.update_collision(7)
                    self.assertEqual(arbiter.limit, 0.0)
                    arbiter.update_interaction(0)
                else:
                    arbiter.update_interaction(0)
                    self.assertEqual(arbiter.limit, 0.0)
                    arbiter.update_collision(7)
                self.assertEqual(arbiter.limit, 3.5)

    def test_all_twelve_input_combinations(self):
        # Explicit expected matrix: collision rows 7, 3, 0, 1; interaction columns 0, 1, 2.
        expected = ((3.5, 1.75, 0.0), (1.75, 1.75, 0.0),
                    (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        for row, collision in enumerate((7, 3, 0, 1)):
            for interaction in (0, 1, 2):
                with self.subTest(collision=collision, interaction=interaction):
                    arbiter = SpeedLimitArbiter()
                    arbiter.update_collision(collision)
                    arbiter.update_interaction(interaction)
                    self.assertEqual(arbiter.limit, expected[row][interaction])

    def test_one_source_cannot_release_the_other_sources_stop(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_collision(0)
        arbiter.update_interaction(2)
        arbiter.update_collision(7)
        self.assertEqual(arbiter.limit, 0.0)
        arbiter.update_interaction(0)
        self.assertEqual(arbiter.limit, 3.5)
        arbiter.update_collision(1)
        arbiter.update_interaction(1)
        self.assertEqual(arbiter.limit, 0.0)

    def test_recovery_uses_the_remaining_reduced_limit(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_collision(3)
        arbiter.update_interaction(2)
        self.assertEqual(arbiter.limit, 0.0)
        arbiter.update_interaction(0)
        self.assertEqual(arbiter.limit, 1.75)
        arbiter.update_collision(7)
        self.assertEqual(arbiter.limit, 3.5)

    def test_unsupported_collision_states_stop_and_valid_input_recovers(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_interaction(0)
        for value in (-1, 2, 4, 5, 6, 100):
            arbiter.update_collision(value)
            self.assertEqual(arbiter.limit, 0.0)
            arbiter.update_collision(7)
            self.assertEqual(arbiter.limit, 3.5)

    def test_unsupported_interaction_states_stop_and_valid_input_recovers(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_collision(7)
        for value in (-1, 3, 7, 100):
            arbiter.update_interaction(value)
            self.assertEqual(arbiter.limit, 0.0)
            arbiter.update_interaction(0)
            self.assertEqual(arbiter.limit, 3.5)

    def test_last_input_values_are_retained_between_updates(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_collision(3)
        arbiter.update_interaction(0)
        for interaction in (1, 0, 1, 0):
            arbiter.update_interaction(interaction)
            self.assertEqual(arbiter.limit, 1.75)

    def test_replan_cap_respects_all_existing_limits_and_restores_them(self):
        expected = ((3.5, 1.75, 0.0), (1.75, 1.75, 0.0),
                    (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        for row, collision in enumerate((7, 3, 0, 1)):
            for interaction in (0, 1, 2):
                with self.subTest(collision=collision, interaction=interaction):
                    arbiter = SpeedLimitArbiter()
                    arbiter.update_collision(collision)
                    arbiter.update_interaction(interaction)
                    baseline = expected[row][interaction]
                    arbiter.update_replanning(True)
                    self.assertEqual(arbiter.limit, min(baseline, 1.75))
                    arbiter.update_replanning(False)
                    self.assertEqual(arbiter.limit, baseline)

    def test_stops_cannot_be_released_by_replan_activity_changes(self):
        arbiter = SpeedLimitArbiter()
        arbiter.update_replanning(True)
        self.assertEqual(arbiter.limit, 0.0)
        arbiter.update_collision(7)
        self.assertEqual(arbiter.limit, 0.0)
        arbiter.update_interaction(0)
        self.assertEqual(arbiter.limit, 1.75)
        arbiter.update_interaction(2)
        for active in (False, True, False):
            arbiter.update_replanning(active)
            self.assertEqual(arbiter.limit, 0.0)
        arbiter.update_interaction(0)
        arbiter.update_replanning(True)
        arbiter.update_collision(1)
        arbiter.update_interaction(0)
        self.assertEqual(arbiter.limit, 0.0)

    def test_callback_order_does_not_change_the_final_limit(self):
        for collision, interaction in itertools.product((7, 3, 0, 1), (0, 1, 2)):
            first, second = SpeedLimitArbiter(), SpeedLimitArbiter()
            first.update_collision(collision)
            first.update_interaction(interaction)
            second.update_interaction(interaction)
            second.update_collision(collision)
            self.assertEqual(first.limit, second.limit)


if __name__ == '__main__':
    unittest.main()
