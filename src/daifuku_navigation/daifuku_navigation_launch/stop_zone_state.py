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
"""Advance the stop number while keeping each detected stop held until B."""

from typing import Final

from .stop_zones import BACKGROUND_SHADE


_STATIONARY_NS: Final = 250_000_000


class StopZoneState:
    """Track progress and keep stop holds independent of the next number."""

    def __init__(self, max_stop_step: int = BACKGROUND_SHADE - 1) -> None:
        self.shade: int | None = None
        self.waiting: int | None = None
        self._last_shade = 0
        self._max_stop_step = max_stop_step
        self._seen_position = False
        self._fault_latched = False
        self._stationary_since: int | None = None
        self._notified = False

    @property
    def holding(self) -> bool:
        return self.shade is None or self.waiting is not None or self._fault_latched

    def observe(self, shade: int | None) -> None:
        """Record the current position. A stop stays latched even after overshoot."""
        self.shade = shade
        if shade is None:
            self._fault_latched |= self._seen_position
            self._stationary_since = None
            return
        self._seen_position = True
        if (self.waiting is None and self._last_shade < shade < BACKGROUND_SHADE
                and (self._last_shade == 0 or shade - self._last_shade <= self._max_stop_step)):
            self._last_shade = shade
            self.waiting = shade
            self._stationary_since = None
            self._notified = False

    def resume(self) -> bool:
        """Accept an acknowledgement only for a hold with a valid position."""
        if self.shade is None or not self.holding:
            return False
        self.waiting = None
        self._fault_latched = False
        self._stationary_since = None
        return True

    def standstill(self, stationary: bool, stamp_ns: int) -> bool:
        """Return true once for a zone stop with sustained low odometry speeds."""
        if self.shade is None or self.waiting is None or self._notified:
            return False
        if not stationary:
            self._stationary_since = None
            return False
        if self._stationary_since is None or stamp_ns < self._stationary_since:
            self._stationary_since = stamp_ns
        self._notified = stamp_ns - self._stationary_since >= _STATIONARY_NS
        return self._notified
