"""Simulated GPS + compass: z = [x, y, theta] + Gaussian noise, at a fixed rate."""
import numpy as np


class GPS:
    def __init__(self, rate, position_std, heading_std, rng):
        # Time between two readings [s].
        self.period = 1.0 / rate
        # Noise standard deviation of x, y and theta.
        self.std = np.array([position_std, position_std, heading_std])
        # Measurement covariance R = diag(std^2), sent to the filters.
        self.covariance = np.diag(self.std**2)
        # Random number generator (shared with the sensors node).
        self.rng = rng
        # Time the next reading is due [s]; None = read at the first call.
        self.next_time = None

    def read(self, time, x, y, theta):
        """Noisy reading of the true pose, or None if no reading is due at this time."""
        if self.next_time is None:
            self.next_time = time
        # Not yet time for a new reading.
        if time < self.next_time:
            return None
        # Schedule the next reading.
        self.next_time = self.next_time + self.period
        # True pose plus independent noise on each component.
        return np.array([x, y, theta]) + self.rng.normal(0, self.std)
