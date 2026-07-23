# Copyright 2026 jetson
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

"""Pure ownership gate for post-watchdog applied-command feedback."""

from dataclasses import dataclass
import math


ZERO_UUID = bytes(16)


@dataclass(frozen=True)
class AppliedFeedbackDecision:
    accepted: bool
    blocked: bool
    reacquired: bool
    own_source: bool
    reason: str
    fault: bool


class AppliedFeedbackGate:
    """Require an applied zero handshake before planner motion resumes."""

    def __init__(self, source_name, source_topic, zero_epsilon=1.0e-6):
        self.source_name = str(source_name)
        self.source_topic = str(source_topic)
        self.zero_epsilon = float(zero_epsilon)
        self.watchdog_instance_id = None
        self.last_apply_sequence = None
        self.last_apply_publish_steady_ns = None
        self.blocked = True

    def observe(self, watchdog_instance_id, apply_sequence,
                apply_publish_steady_ns, watchdog_stop, source_name,
                source_topic, command_values):
        instance_id = bytes(watchdog_instance_id)
        sequence = int(apply_sequence)
        publish_ns = int(apply_publish_steady_ns)
        values = tuple(float(value) for value in command_values)
        valid = (
            len(instance_id) == 16 and instance_id != ZERO_UUID and
            sequence > 0 and publish_ns > 0 and
            all(math.isfinite(value) for value in values))
        if not valid:
            self.blocked = True
            return AppliedFeedbackDecision(
                accepted=False, blocked=True, reacquired=False,
                own_source=False, reason='invalid_applied_feedback',
                fault=True)

        if (self.last_apply_publish_steady_ns is not None and
                publish_ns <= self.last_apply_publish_steady_ns):
            return AppliedFeedbackDecision(
                accepted=False, blocked=self.blocked, reacquired=False,
                own_source=False, reason='stale_applied_feedback',
                fault=False)

        same_watchdog = instance_id == self.watchdog_instance_id
        if (same_watchdog and self.last_apply_sequence is not None and
                sequence <= self.last_apply_sequence):
            return AppliedFeedbackDecision(
                accepted=False, blocked=self.blocked, reacquired=False,
                own_source=False, reason='replayed_applied_feedback',
                fault=False)

        if not same_watchdog:
            self.watchdog_instance_id = instance_id
            self.blocked = True
        self.last_apply_sequence = sequence
        self.last_apply_publish_steady_ns = publish_ns

        own_source = (
            not bool(watchdog_stop) and
            str(source_name) == self.source_name and
            str(source_topic) == self.source_topic)
        if watchdog_stop:
            self.blocked = True
            return AppliedFeedbackDecision(
                accepted=True, blocked=True, reacquired=False,
                own_source=False, reason='watchdog_stop', fault=True)
        if not own_source:
            self.blocked = True
            return AppliedFeedbackDecision(
                accepted=True, blocked=True, reacquired=False,
                own_source=False, reason='planner_overridden', fault=False)

        speed = values[2]
        if self.blocked:
            if abs(speed) <= self.zero_epsilon:
                self.blocked = False
                return AppliedFeedbackDecision(
                    accepted=True, blocked=False, reacquired=True,
                    own_source=True, reason='applied_zero_handshake',
                    fault=False)
            return AppliedFeedbackDecision(
                accepted=True, blocked=True, reacquired=False,
                own_source=True, reason='unsafe_positive_reacquire',
                fault=True)

        return AppliedFeedbackDecision(
            accepted=True, blocked=False, reacquired=False,
            own_source=True, reason='applied_active', fault=False)
