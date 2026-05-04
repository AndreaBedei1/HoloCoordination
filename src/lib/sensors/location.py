"""
location.py
-----------

Defines the Location Sensor wrapper for HoloOcean simulations.
"""

from lib.sensors.base import BaseSensor


class LocationSensor(BaseSensor):
    """
    Ground-truth position sensor.

    This state sensor returns the sensor position in the global frame as
    ``[x, y, z]``. It is useful for debugging, logging, and evaluating
    navigation or coordination experiments.
    """

    def __init__(self, Hz: int = 30, socket: str = "COM", **kwargs):
        super().__init__(
            sensor_type="LocationSensor",
            socket=socket,
            Hz=Hz,
            **kwargs,
        )
