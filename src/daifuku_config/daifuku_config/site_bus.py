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

"""場所の告知 (/daifuku/site) のトピック名と QoS.

site_manager が次に立てる場所を絶対名で告知する。
後から購読しても最新の選択を受け取れるよう latch する。
"""

import json

from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSHistoryPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
)

SITE_TOPIC = '/daifuku/site'

LATCHED = QoSProfile(
    depth=1,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


def encode_site(site, path):
    """site_manager が流す JSON。キー順を固定して指紋と見比べやすくする."""
    return json.dumps(
        {'site': site, 'file': path},
        ensure_ascii=False, sort_keys=True,
    )
