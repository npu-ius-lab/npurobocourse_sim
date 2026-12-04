import signal

import rclpy


def spin_until_sigint(node):
    """Spin until SIGINT without hiding unrelated runtime errors.

    rclpy may occasionally surface a message-conversion RuntimeError when
    SIGINT interrupts a subscription read. Only that confirmed signal path is
    allowed to terminate the spin normally.
    """
    sigint_received = False

    def _handle_sigint(_signum, _frame):
        nonlocal sigint_received
        sigint_received = True
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _handle_sigint)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except RuntimeError:
        if not sigint_received:
            raise
