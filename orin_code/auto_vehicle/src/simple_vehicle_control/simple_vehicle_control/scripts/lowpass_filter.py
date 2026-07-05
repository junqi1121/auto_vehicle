#!/usr/bin/env python

class LowPassFilter(object):
    """Low pass filter for smoothing velocity measurements"""

    def __init__(self, tau, ts):
        """
        Initialize low pass filter

        Args:
            tau: time constant
            ts: sample time
        """
        self.a = 1.0 / (tau / ts + 1.0)
        self.b = tau / ts / (tau / ts + 1.0)
        self.last_val = 0.0
        self.ready = False

    def get(self):
        """Get last filtered value"""
        return self.last_val

    def filt(self, val):
        """
        Apply low pass filter to value

        Args:
            val: raw value to filter

        Returns:
            filtered value
        """
        if self.ready:
            val = self.a * val + self.b * self.last_val
        else:
            self.ready = True

        self.last_val = val
        return val
