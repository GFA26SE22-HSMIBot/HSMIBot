"""WonderEcho I2C transport: recognition and preset playback."""

from __future__ import annotations

import threading

from smbus2 import SMBus


class WonderEchoI2C:
    ADDRESS = 0x34
    RECOGNITION_REGISTER = 0x64
    PLAYBACK_REGISTER = 0x6E

    COMMAND_PHRASE = 0x00
    ANNOUNCEMENT = 0xFF

    def __init__(self, bus_number=1, address=ADDRESS, bus_factory=SMBus):
        self._bus_number = bus_number
        self._address = address
        self._bus_factory = bus_factory
        self._lock = threading.Lock()

    def read_command_id(self):
        """Read the last recognized command ID; zero means none."""
        with self._lock:
            with self._bus_factory(self._bus_number) as bus:
                result = bus.read_i2c_block_data(
                    self._address,
                    self.RECOGNITION_REGISTER,
                    1,
                )

        if len(result) != 1 or not 0 <= result[0] <= 255:
            raise OSError("Invalid WonderEcho recognition response")

        return result[0]

    def request_playback(self, phrase_type, phrase_id):
        """Request a preset phrase; does not confirm playback completion."""
        if phrase_type not in (
            self.COMMAND_PHRASE,
            self.ANNOUNCEMENT,
        ):
            raise ValueError("Unsupported WonderEcho phrase type")

        if type(phrase_id) is not int or not 1 <= phrase_id <= 255:
            raise ValueError("phrase_id must be an integer from 1 to 255")

        with self._lock:
            with self._bus_factory(self._bus_number) as bus:
                bus.write_i2c_block_data(
                    self._address,
                    self.PLAYBACK_REGISTER,
                    [phrase_type, phrase_id],
                )

        return {
            "request_sent": True,
            "playback_confirmed": False,
            "phrase_type": phrase_type,
            "phrase_id": phrase_id,
        }
