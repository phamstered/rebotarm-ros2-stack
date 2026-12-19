#!/usr/bin/env python3
"""Read-only STM32 relay. Keep the Python entry point used by Robot Console."""

import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix

from feedback_clock import FeedbackClock


class RelayClock(FeedbackClock):
    """Keep all source-time decisions in the same clock as the Python tests."""

    def admit(self, sec, nanosec, now, steady):
        if sec < 0 or not 0 <= nanosec < 1000000000:
            self.invalidate('反馈时间戳格式无效')
            return False
        return self.observe(sec * 1000000000 + nanosec, now, steady)

    def status(self, steady):
        self.refresh(steady)
        return json.dumps({
            'state': self.state, 'message': self.message,
            'generation': self.generation,
            'source_offset_ms': self.offset_ms,
            'feedback_age_ms': None if self.last_received is None else
            (steady - self.last_received) / 1000000,
        })


if __name__ == '__main__':
    # Under colcon --symlink-install, sys.path[0] resolves to the source
    # directory. The extension lives beside the *installed* launcher.
    package = 'microros_stm32h723_bridge'
    sys.path.insert(0, str(Path(get_package_prefix(package)) / 'lib' / package))
    import _stm32_feedback

    try:
        _stm32_feedback.run(sys.argv, RelayClock())
    except KeyboardInterrupt:
        # rclcpp shuts down on SIGINT and also chains Python's signal handler.
        pass
