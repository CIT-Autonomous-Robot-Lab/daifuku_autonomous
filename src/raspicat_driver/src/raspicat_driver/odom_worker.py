# Copyright 2026 Keita Sekiguchi / nop
#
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

"""Schedule wheel odometry without routing each tick through the ROS executor."""

from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from functools import partial
from threading import Event
from time import monotonic

from rclpy.executors import Executor


def _propagate_failure(executor: Executor, future: Future[None]) -> None:
    """Keep unexpected odometry errors fatal to the node, as with a ROS timer."""
    if future.exception() is not None and executor.context.ok():
        executor.create_task(future.result)


class OdomWorker:
    """Run one I2C/odometry callback at a time while the driver is active."""

    def __init__(self, tick: Callable[[], None]) -> None:
        self._tick = tick
        self._stop = Event()
        self._pool: ThreadPoolExecutor | None = None

    def start(self, period: float, executor: Executor | None) -> None:
        self._stop.clear()
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='raspicat_odom')
        future = self._pool.submit(self._run, period)
        if executor is not None:
            future.add_done_callback(partial(_propagate_failure, executor))

    def stop(self) -> None:
        self._stop.set()
        if self._pool is not None:
            self._pool.shutdown()
            self._pool = None

    def _run(self, period: float) -> None:
        deadline = monotonic() + period
        while not self._stop.wait(max(0.0, deadline - monotonic())):
            self._tick()
            deadline += period
            now = monotonic()
            if deadline <= now:
                # After a stalled read, skip missed ticks rather than catching up.
                deadline += ((now - deadline) // period + 1) * period
