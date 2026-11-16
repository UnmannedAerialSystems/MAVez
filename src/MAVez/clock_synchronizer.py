# clock_synchronizer.py
# version: 1.0.0
# Original Author: Taiyo Molessa
# Creation Date: 2026-11-11
# Last Modified: 2026-11-13
# Organization: PSU UAS

import time
import asyncio

class ClockSynchronizer:
    """
        Synchronizes ArduPilot time with local monotonic time.
        offset = ArduPilot time - local monotonic time.
    """
    def __init__(self):
        self.offset_ns: int | None = None
        self.rtt_ns: int | None = None
        self.pending_ts1: int | None = None
        self.pending_response: asyncio.Future | None = None

        self.samples: list[tuple[int, int, int]] = [] # List of (offset, rtt, t4_ns) for prioritization
        self.last_selected_sample_ns: int | None = None
        self.last_successful_sync_ns: int | None = None
        self.MAX_SAMPLES = 10
        self.ALPHA = 0.2 # for EMA smoothing of offset
        self.MAX_SYNC_AGE_NS = 10_000_000_000 # 10s

    def process_timesync_response(self, t1_ns: int, tc1_ns: int, t4_ns: int) -> bool:
        """
            Processes a timesync response from ArduPilot and calculates the offset, midpoint, and round-trip time.

            Args:
                t1_ns (int): Local monotonic time when the request was sent (in nanoseconds).
                tc1_ns (int): ArduPilot time when the request was received (in nanoseconds).
                t4_ns (int): Local monotonic time when the response was received (in nanoseconds).
            
            Returns:
                bool: True if processed successfully, False if failed.
        """
        rtt = t4_ns - t1_ns # round trip time
        if rtt <= 0:
            return False
        offset = tc1_ns - (t1_ns + t4_ns) // 2 # Offset

        self.samples.append((offset, rtt, t4_ns))
        if len(self.samples) > self.MAX_SAMPLES:
            self.samples.pop(0)
        
        self.update_offset()
        self.last_successful_sync_ns = t4_ns
        return True

    def handle_timesync_message(self, message: dict, received_ns: int) -> None:
        """
            Handles a timesync message from ArduPilot. If the message is a response to a pending request,
            it processes the response and calculates the offset and round-trip time.

            Args:
                message (dict): The timesync message received from ArduPilot.
                received_ns (int): Local monotonic time when the message was received (in nanoseconds).
        """
        if self.pending_ts1 is not None and self.pending_response is not None and message.get('ts1') == self.pending_ts1 and message.get('tc1') != 0:
            tc1_ns = message['tc1']
            if not self.pending_response.done():
                success = self.process_timesync_response(self.pending_ts1, tc1_ns, received_ns)
                self.pending_response.set_result(success)

    def update_offset(self) -> bool:
        """
            Updates offset based on collected samples

            Returns:
                bool: True if offset was updated, False if failed.
        """
        self.expire_old_samples()
        if not self.samples:
            return False

        min_sample = min(self.samples, key=lambda x: x[1]) # select sample based on lowest rtt
        if min_sample[2] == self.last_selected_sample_ns:
            return False

        # prevent a stale offset from influencing the next offset calculation
        previous_stale = self.last_selected_sample_ns is None or time.monotonic_ns() - self.last_selected_sample_ns >= self.MAX_SYNC_AGE_NS
        if self.offset_ns is None or previous_stale:
            self.offset_ns = min_sample[0]
        else:
            self.offset_ns = int((1 - self.ALPHA) * self.offset_ns + self.ALPHA * min_sample[0])
        self.rtt_ns = min_sample[1]
        self.last_selected_sample_ns = min_sample[2]
        return True

    def get_sync_age(self) -> float | None:
        """
            Returns the time since the last successful TIMESYNC exchange.
            
            Returns:
                float | None: Age in seconds, or None if never synchronzied.
        """
        if self.last_successful_sync_ns is None:
            return None
        return (time.monotonic_ns - self.last_successful_sync_ns) / 1_000_000_000

    def is_synchronized(self) -> bool:
        """
            Checks whether clock synchronization is currently valid.
        """
        if self.offset_ns is None or self.last_successful_sync_ns is None or self.last_selected_sample_ns is None:
            return False
        now_ns = time.monotonic_ns()

        successful_age_ns = now_ns - self.last_successful_sync_ns
        selected_age_ns = now_ns - self.last_selected_sample_ns
        return successful_age_ns < self.MAX_SYNC_AGE_NS and selected_age_ns < self.MAX_SYNC_AGE_NS

    def invalidate(self) -> None:
        """
            Invalidate clock synchronization after connection loss.
        """
        self.last_successful_sync_ns = None
        self.last_selected_sample_ns = None
        self.samples.clear()

    def expire_old_samples(self) -> None:
        """
            Removes samples that are older than MAX_SYNC_AGE_NS.
        """
        now_ns = time.monotonic_ns()
        self.samples = [(offset, rtt, t4_ns) for (offset, rtt, t4_ns) in self.samples if now_ns - t4_ns < self.MAX_SYNC_AGE_NS]

    def to_autopilot_time(self, local_ns: int) -> int | None:
        """
            Converts local monotonic time to ArduPilot time using the calculated offset.

            Args:
                local_ns (int): Local monotonic time in nanoseconds.

            Returns:
                int | None: Corresponding ArduPilot time in nanoseconds, or None if offset is not set.
        """
        if not self.is_synchronized():
            return None
        return local_ns + self.offset_ns

    def to_local_time(self, autopilot_ns: int) -> int | None:
        """
            Converts ArduPilot time to local monotonic time using the calculated offset.

            Args:
                autopilot_ns (int): ArduPilot time in nanoseconds.

            Returns:
                int | None: Corresponding local monotonic time in nanoseconds, or None if offset is not set.
        """
        if not self.is_synchronized():
            return None
        return autopilot_ns - self.offset_ns

if __name__ == "__main__":
    clock = ClockSynchronizer()

    now = time.monotonic_ns()

    # Simulate valid synchronization
    clock.offset_ns = -5_000_000_000
    clock.last_successful_sync_ns = now
    clock.last_selected_sample_ns = now
    clock.samples.append((-5_000_000_000, 2_000_000, now))

    assert clock.is_synchronized()
    assert clock.to_autopilot_time(now) is not None

    # Simulate connection loss
    clock.invalidate()

    assert not clock.is_synchronized()
    assert clock.to_autopilot_time(now) is None
    assert clock.to_local_time(1_000_000_000) is None

    # Retain last estimate for debugging
    assert clock.offset_ns == -5_000_000_000
    assert clock.samples == []

    print("Synchronization invalidation test passed!")