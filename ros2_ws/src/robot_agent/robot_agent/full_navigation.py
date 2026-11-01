"""One in-process Agent execution owner for the opt-in MQTT navigation runtime.

No ROS request subscription: only the Gateway's admitted durable command can
start this executor. Nav2 remains the existing Nav2NavigationAdapter.
"""

import threading


def create_nav2_adapter():
    from robot_agent.adapters.nav2_navigation import Nav2NavigationAdapter
    return Nav2NavigationAdapter(action_name='/full/navigate_to_pose',
        speed_limit_topic='/full/speed_limit', server_timeout=1.0, cancel_timeout=0.5)


class NavigationExecution:
    def __init__(self, adapter):
        self.adapter = adapter
        self.lock = threading.Lock()
        self.thread = None
        self.result = None
        self.stopped = False
        self.faulted = False
        # Backend CANCEL: the outcome is decided by Nav2's cancel confirmation.
        self.clean_stop = False
        self.confirming = False

    def start(self, params):
        with self.lock:
            if self.thread is not None or self.faulted or self.confirming:
                raise RuntimeError('NAVIGATION_OWNER_BUSY_OR_FAULTED')
            self.stopped = self.clean_stop = False
            self.result = None
            self.thread = threading.Thread(target=self._execute, args=(params,), daemon=True)
            self.thread.start()

    def _execute(self, params):
        try:
            result = self.adapter.move_to_point(**params)
        except Exception:
            result = None
        with self.lock:
            self.result = result
            if self.clean_stop:
                return
            if result is None or not result.success or self.stopped:
                self.faulted = True

    def poll(self):
        with self.lock:
            if self.thread is None or self.thread.is_alive() or self.confirming:
                return False, None
            result = self.result
            self.thread = None
            return True, result

    def idle(self):
        with self.lock:
            return self.thread is None and not self.confirming

    def clear_fault(self):
        """Clears the failure latch only when no goal worker or cancel confirmation is still running."""
        with self.lock:
            if self.thread is None and not self.confirming:
                self.faulted = False
            return not self.faulted

    def stop_cleanly(self):
        """Backend CANCEL after the caller revoked the motor lease.

        Unlike cancel(), a confirmed Nav2 cancellation leaves the owner usable.
        An unconfirmed or failed cancellation latches the fault as before.
        """
        with self.lock:
            if self.thread is None or self.stopped:
                return
            self.stopped = True
            if not self.thread.is_alive():
                return  # already finished; its own outcome stands
            self.clean_stop = self.confirming = True

        def confirm():
            try:
                confirmed = bool(self.adapter.cancel_current_goal(timeout=0.5).success)
            except Exception:
                confirmed = False
            with self.lock:
                self.confirming = False
                if not confirmed:
                    self.faulted = True
        threading.Thread(target=confirm, daemon=True).start()

    def cancel(self):
        # The caller must revoke the motor lease BEFORE this method. Cancellation
        # is best effort and must never block the authority/watchdog timer.
        with self.lock:
            if self.stopped:
                self.faulted = True
                return
            self.stopped = self.faulted = True
        def cancel():
            try:
                self.adapter.cancel_current_goal(timeout=0.5)
            except Exception:
                pass
        threading.Thread(target=cancel, daemon=True).start()

    def close(self):
        self.cancel()
        # The worker is a daemon. Do not wait for a stuck action result while
        # stopping motor authority. The bridge and RRC have independent timeouts.
        self.adapter.close()
