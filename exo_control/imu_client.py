"""控制程序访问本机 IMU 汇集服务（imu_hub）的客户端。"""
from __future__ import annotations

import json
import os
import threading
import time
from urllib import error, request

HUB_URL = "http://127.0.0.1:8090"


class ImuHubError(RuntimeError):
    pass


class ImuClient:
    def __init__(self, url=HUB_URL, timeout=1.5):
        self.url = url.rstrip("/")
        self.timeout = timeout
        self.lock = threading.Lock()
        self.cached = None
        self.cached_at = 0.0

    def _call(self, path, payload=None, timeout=None):
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        req = request.Request(self.url + path, data=data, method="GET" if data is None else "POST",
                              headers={"Content-Type": "application/json"})
        try:
            with request.urlopen(req, timeout=timeout or self.timeout) as response:
                return json.loads(response.read())
        except error.HTTPError as exc:
            try:
                message = json.loads(exc.read()).get("message") or str(exc)
            except ValueError:
                message = str(exc)
            raise ImuHubError(message) from None
        except (OSError, ValueError) as exc:
            raise ImuHubError("IMU 汇集服务未运行或无响应：" + str(exc)) from None

    def status(self, max_age=0.3):
        """带短缓存的状态，网页每次刷新都调用也不会频繁请求。失败时返回 None。"""
        with self.lock:
            if self.cached is not None and time.monotonic() - self.cached_at < max_age:
                return self.cached
        try:
            value = self._call("/status")
        except ImuHubError:
            value = None
        with self.lock:
            self.cached, self.cached_at = value, time.monotonic()
        return value

    def ready_count(self):
        status = self.status()
        return (status or {}).get("ready_count", 0), (status or {}).get("total", 7)

    def all_ready(self):
        ready, total = self.ready_count()
        return ready >= total > 0

    def window(self, start_ns, end_ns):
        return self._call(f"/window?start_ns={int(start_ns)}&end_ns={int(end_ns)}", timeout=5)["segments"]

    def start_recording(self, directory, prefix, clock):
        return self._call("/record/start", {"directory": str(directory), "prefix": prefix, "clock": clock,
                                            "owner_pid": os.getpid()}, timeout=5)

    def stop_recording(self, reason="control_stop"):
        return self._call("/record/stop", {"reason": reason}, timeout=20)
