"""Station 103. A read is passive. Only an explicit launch may correct HyperSmooth."""
import argparse
import concurrent.futures
import hashlib
import json
import time
import urllib.request

# Fixed USB links, pinned by serial digest. Never take camera addresses from HTTP clients.
CAMERAS = {
    "camera_high": ("http://172.29.176.51:8080", "9d866d6c02ca70a332c751e56009b5c93f2cfdf8f4f6d677db49c450d5645154"),
    "camera_low": ("http://172.27.128.51:8080", "ca7e040a010e5a73fb22a9c0ba115f14576f832581499154538f06fc6b981aab"),
}


class Blocked(RuntimeError):
    pass


def request(base, path):
    # No proxies or redirects to other devices. Every command has a finite timeout.
    class Direct(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *args):
            raise Blocked("redirect")
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), Direct())
    with opener.open(base + "/gopro/camera/" + path, timeout=1.2) as reply:
        data = reply.read(131072)
        return json.loads(data) if data.strip() else {}


def read(base, digest, call):
    serial = call(base, "info").get("serial_number")
    if not isinstance(serial, str) or hashlib.sha256(serial.encode()).hexdigest() != digest:
        raise Blocked("identity")
    state = call(base, "state")
    value = state.get("settings", {}).get("135")
    if type(value) is not int or value < 0:
        raise Blocked("unknown")
    return value, state.get("status", {}).get("10")


def device(name, correct, call):
    base, digest = CAMERAS[name]
    result = {"state": "unavailable", "changed": False}
    try:
        value, busy = read(base, digest, call)
        if value == 0:
            return dict(result, state="off")
        if not correct:
            return dict(result, state="on")
        if busy != 0:
            raise Blocked("busy")
        call(base, "control/wired_usb?p=1")
        try:
            call(base, "control/set_ui_controller?p=2")
            try:
                value, busy = read(base, digest, call)
                if busy != 0:
                    raise Blocked("busy")
                if value:
                    call(base, "setting?setting=135&option=0")
                    time.sleep(0.45)
            finally:
                call(base, "control/set_ui_controller?p=0")
        finally:
            call(base, "control/wired_usb?p=0")
        if read(base, digest, call)[0] != 0:
            raise Blocked("failed")
        return dict(result, state="off", changed=True)
    except Blocked as error:
        result["state"] = str(error)
    except Exception:
        # Never present an unreadable response as an off value or expose the USB URL.
        pass
    return result


def inspect_pair(correct=False, call=request):
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {name: pool.submit(device, name, correct, call) for name in CAMERAS}
        return {name: job.result() for name, job in jobs.items()}


def require_off(call=request):
    pair = inspect_pair(True, call)
    # If one took longer to configure, verify both again after releasing USB control.
    if any(row["changed"] for row in pair.values()):
        fresh = inspect_pair(False, call)
        for key, row in pair.items():
            if row["state"] == "off":
                row["state"] = fresh[key]["state"]
    report = " ".join(k + "=" + v["state"] + ("(reset)" if v["changed"] else "")
                      for k, v in pair.items())
    if not all(v["state"] == "off" for v in pair.values()):
        raise Blocked("GoPro HyperSmooth check failed: " + report)
    print("[GoPro] HyperSmooth " + report, flush=True)
    return pair


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--enforce", action="store_true")
    if parser.parse_args().enforce:
        require_off()
    else:
        report = inspect_pair()
        print(json.dumps(report))
        raise SystemExit(0 if all(r["state"] == "off" for r in report.values()) else 1)
