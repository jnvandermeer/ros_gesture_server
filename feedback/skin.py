# control/feedback/skin.py

from .base import BaseFeedback

class SkinFeedback(BaseFeedback):
    """
    Feedback interface for custom on-skin sensors (e.g., pressure, flex, bioelectric).
    Currently a placeholder.
    """

    def __init__(self):
        # You can initialize sensor buffers, threading, or ROS/LSL subscribers later
        self.sensors = {}  # Placeholder for sensor ID -> value
        # e.g., self.sensors = {'sensor_1': 0.0, 'sensor_2': 0.0}
        pass

    def get_skin_value(self, sensor_id):
        """
        Return the most recent value for a given on-skin sensor.
        Placeholder: returns None or dummy.
        """
        return self.sensors.get(sensor_id, None)

