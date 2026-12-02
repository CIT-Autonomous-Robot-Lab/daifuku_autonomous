# Copyright 2026 Keita Sekiguchi / nop
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Hold a stop until acknowledged and scope the acknowledgement to one visit."""

from typing import Final

from .stop_zones import BACKGROUND, ZoneId


_STATIONARY_NS: Final = 250_000_000


class StopZoneState:
    """Retain the acknowledgement and evidence of standstill across observations."""

    def __init__(self) -> None:
        self.zone: ZoneId | None = None
        self.waiting: ZoneId | None = None
        self._released: ZoneId | None = None
        self._seen_position = False
        self._fault_latched = False
        self._stationary_since: int | None = None
        self._notified = False

    @property
    def holding(self) -> bool:
        return self.zone is None or self.waiting is not None or self._fault_latched

    def observe(self, zone: ZoneId | None) -> None:
        """Record the current position. A stop stays latched even after overshoot."""
        self.zone = zone
        if zone != self._released:
            self._released = None
        if zone is None:
            self._fault_latched |= self._seen_position
            self._stationary_since = None
            return
        self._seen_position = True
        if zone != BACKGROUND and zone != self._released and zone != self.waiting:
            self.waiting = zone
            self._stationary_since = None
            self._notified = False

    def resume(self) -> bool:
        """Accept an acknowledgement only for a hold with a valid position."""
        if self.zone is None or not self.holding:
            return False
        self._released = self.zone if self.zone == self.waiting else None
        self.waiting = None
        self._fault_latched = False
        self._stationary_since = None
        return True

    def standstill(self, stationary: bool, stamp_ns: int) -> bool:
        """Return true once for a zone stop with sustained low odometry speeds."""
        if self.zone is None or self.waiting is None or self._notified:
            return False
        if not stationary:
            self._stationary_since = None
            return False
        if self._stationary_since is None or stamp_ns < self._stationary_since:
            self._stationary_since = stamp_ns
        self._notified = stamp_ns - self._stationary_since >= _STATIONARY_NS
        return self._notified
