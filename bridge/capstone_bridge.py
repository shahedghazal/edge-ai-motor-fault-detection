import argparse
import getpass
import json
import math
import secrets
import sqlite3
import time
import urllib.request
import urllib.error
from datetime import datetime, timedelta, timezone
from pathlib import Path

TB_URL = "http://localhost:9090"
CS_SERVER = "YOUR_CHIRPSTACK_HOST:8080"
CS_DEV_EUI = "YOUR_DEV_EUI"

COMMAND_KEY = "capstone_profile_command_v2"
DISPATCH_KEY = "capstone_profile_dispatch_v2"
DB_PATH = Path(__file__).with_name("bridge_state.sqlite3")

POLL_SECONDS = 5
COMMAND_MAX_AGE_MS = 120000
DEVICE_MAX_AGE_MS = 300000


def tb_request(path, token, data=None):
    headers = {
        "X-Authorization": "Bearer " + token,
        "Content-Type": "application/json"
    }
    body = json.dumps(data).encode() if data is not None else None
    request = urllib.request.Request(
        TB_URL + path,
        data=body,
        headers=headers,
        method="POST" if body is not None else "GET"
    )
    with urllib.request.urlopen(request, timeout=12) as response:
        raw = response.read().decode()
        return json.loads(raw) if raw.strip() else None


def get_command(token, device_id):
    path = (
        f"/api/plugins/telemetry/DEVICE/{device_id}"
        f"/values/attributes/SERVER_SCOPE?keys={COMMAND_KEY}"
    )
    for item in tb_request(path, token) or []:
        if item.get("key") == COMMAND_KEY:
            value = item["value"]
            return json.loads(value) if isinstance(value, str) else value
    return None


def get_telemetry(token, device_id, include_raw=False):
    """Read both ThingsBoard key styles without letting null shadow valid data.

    Select the newest *valid numeric* reading for each logical field. A fresh
    null does not prove the device is online: readiness still checks that the
    chosen valid version-3 reading is no more than 5 minutes old.
    """
    logical_keys = [
        "packet_version", "profile_ack_seq", "profile_ack_cmd",
        "profile_ack_arg", "profile_ack_status",
        "stored_profile_mask", "selected_mask", "mode"
    ]
    requested_keys = [
        actual_key
        for key in logical_keys
        for actual_key in ("data_" + key, key)
    ]
    path = (
        f"/api/plugins/telemetry/DEVICE/{device_id}"
        f"/values/timeseries?keys={','.join(requested_keys)}"
    )
    raw_data = tb_request(path, token) or {}
    result = {}

    for key in logical_keys:
        candidates = []
        for actual_key in ("data_" + key, key):
            readings = raw_data.get(actual_key)
            if not isinstance(readings, list) or not readings:
                continue
            point = readings[0]
            if not isinstance(point, dict):
                continue
            try:
                timestamp = int(point["ts"])
            except (KeyError, ValueError, TypeError, OverflowError):
                continue
            # Critical fix: ThingsBoard may contain a newer null placeholder
            # under an old key, while data_<key> has a valid value.
            if tele_value({key: point}, key) is None:
                continue
            candidates.append((timestamp, point))

        if candidates:
            result[key] = max(candidates, key=lambda item: item[0])[1]

    return (result, raw_data) if include_raw else result


def tele_value(tele, key):
    """Accept integer telemetry encoded as 3, '3', or '3.0'."""
    try:
        raw = tele[key]["value"]
        if isinstance(raw, bool):
            return None
        number = float(raw)
        if not math.isfinite(number) or not number.is_integer():
            return None
        return int(number)
    except (KeyError, TypeError, ValueError, OverflowError):
        return None

def tele_time(tele, key):
    try:
        return int(tele[key]["ts"])
    except (KeyError, TypeError, ValueError):
        return 0


def save_status(token, device_id, record):
    value = {
        "id": record["id"],
        "kind": record["kind"],
        "status": record["status"],
        "message": record.get("message", ""),
        "seq": record.get("seq", 0),
        "updatedAt": int(time.time() * 1000)
    }
    if "queueItemId" in record:
        value["queueItemId"] = record["queueItemId"]

    tb_request(
        f"/api/plugins/telemetry/DEVICE/{device_id}/SERVER_SCOPE",
        token,
        {DISPATCH_KEY: value}
    )


def encode_command(command, device_id):
    now = int(time.time() * 1000)

    if not isinstance(command, dict):
        raise ValueError("Invalid command")

    if command.get("deviceId") != device_id:
        raise ValueError("Wrong ThingsBoard device")

    command_id = command.get("id")
    if not isinstance(command_id, str) or not command_id:
        raise ValueError("Missing command ID")

    requested = command.get("requestedAt")
    if type(requested) not in (int, float):
        raise ValueError("Missing request timestamp")

    age = now - requested
    if age < 0 or age > COMMAND_MAX_AGE_MS:
        raise ValueError("Expired or future-dated command")

    kind = command.get("kind")

    if kind == "train":
        code = 1
        argument = command.get("slot")
        minimum, maximum = 1, 6
    elif kind == "select":
        code = 6
        argument = command.get("mask")
        minimum, maximum = 1, 63
    elif kind == "delete":
        code = 7
        argument = command.get("slot")
        minimum, maximum = 1, 6
    else:
        raise ValueError("Unsupported command")

    if type(argument) is not int or not minimum <= argument <= maximum:
        raise ValueError("Invalid command argument")

    return kind, code, argument


def init_database():
    db = sqlite3.connect(DB_PATH)
    db.execute("""
        CREATE TABLE IF NOT EXISTS commands (
            id TEXT PRIMARY KEY,
            record TEXT NOT NULL
        )
    """)
    db.execute("""
        CREATE TABLE IF NOT EXISTS settings (
            name TEXT PRIMARY KEY,
            value TEXT NOT NULL
        )
    """)
    db.commit()
    return db


def read_record(db, command_id):
    row = db.execute(
        "SELECT record FROM commands WHERE id=?",
        (command_id,)
    ).fetchone()
    return json.loads(row[0]) if row else None


def write_record(db, record):
    db.execute(
        "INSERT OR REPLACE INTO commands VALUES (?, ?)",
        (record["id"], json.dumps(record))
    )
    db.commit()


def get_setting(db, name):
    row = db.execute(
        "SELECT value FROM settings WHERE name=?", (name,)
    ).fetchone()
    return row[0] if row else None


def set_setting(db, name, value):
    db.execute(
        "INSERT OR REPLACE INTO settings VALUES (?, ?)",
        (name, str(value))
    )
    db.commit()


def pending_records(db):
    rows = db.execute("SELECT record FROM commands")
    return [
        json.loads(row[0]) for row in rows
        if json.loads(row[0])["status"] in ("queued", "accepted", "cancelling")
    ]


# Version-3 firmware sends these fields together. If the ThingsBoard codec
# omitted/misformatted packet_version, they provide independent v3 evidence.
# Do NOT accept a valid, explicit non-v3 version (such as version 2).
V3_ONLY_FIELDS = (
    "profile_ack_seq", "profile_ack_cmd", "profile_ack_arg",
    "profile_ack_status", "stored_profile_mask",
)


def v3_evidence_reason(tele):
    """None only when all v3-only fields are valid, recent and co-timestamped."""
    now = int(time.time() * 1000)
    times = []
    for key in V3_ONLY_FIELDS:
        point = tele.get(key)
        if not isinstance(point, dict):
            return f"Missing v3-only telemetry field: {key}"
        if tele_value(tele, key) is None:
            return f"Invalid v3-only telemetry value for {key}: {point.get('value')!r}"
        ts = tele_time(tele, key)
        if ts <= 0:
            return f"Invalid timestamp for v3-only field: {key}"
        age = now - ts
        if age < 0:
            return f"Future timestamp for v3-only field: {key}"
        if age > DEVICE_MAX_AGE_MS:
            return f"Stale v3-only telemetry field: {key} ({age/1000:.0f}s old)"
        times.append(ts)
    if max(times) - min(times) > 10000:
        return "v3-only fields were not reported together (over 10s apart)"
    return None


def device_readiness_reason(tele):
    """Require fresh version 3 OR fresh, coherent v3-only payload fields."""
    version_point = tele.get("packet_version")
    version = tele_value(tele, "packet_version")
    if version is not None and version != 3:
        return f"Expected packet version 3, received {version_point.get('value')!r}."

    if version == 3:
        timestamp = tele_time(tele, "packet_version")
        if timestamp <= 0:
            return "Packet version has no valid telemetry timestamp."
        age_ms = int(time.time() * 1000) - timestamp
        if age_ms < 0:
            return f"Packet timestamp is {-age_ms / 1000:.1f}s in the future. Check computer clock."
        if age_ms > DEVICE_MAX_AGE_MS:
            return (
                f"Latest v3 packet in ThingsBoard is {age_ms / 1000:.0f}s old "
                f"(maximum {DEVICE_MAX_AGE_MS / 1000:.0f}s)."
            )
        return None

    # No usable version value. Only proceed if the decoded v3-specific fields
    # independently prove a recent v3 packet was received.
    evidence_problem = v3_evidence_reason(tele)
    if evidence_problem is None:
        return None
    raw_version = version_point.get("value") if isinstance(version_point, dict) else None
    return (
        f"packet_version is not usable (raw={raw_version!r}), and "
        f"v3 fallback cannot verify the packet: {evidence_problem}. "
        "Inspect the ThingsBoard uplink decoder."
    )


def device_is_ready(tele):
    return device_readiness_reason(tele) is None

def check_ack(record, tele):
    # Use the same strict v3 check for acknowledgments as for dispatch.
    if not device_is_ready(tele):
        return None

    fields = [
        "profile_ack_seq", "profile_ack_cmd",
        "profile_ack_arg", "profile_ack_status"
    ]

    timestamps = [tele_time(tele, key) for key in fields]
    if min(timestamps) < record.get("queuedAt", 0):
        return None

    if max(timestamps) - min(timestamps) > 5000:
        return None

    if tele_value(tele, "profile_ack_seq") != record["seq"]:
        return None
    if tele_value(tele, "profile_ack_cmd") != record["code"]:
        return None
    if tele_value(tele, "profile_ack_arg") != record["arg"]:
        return None

    result = tele_value(tele, "profile_ack_status")

    if result == 1:
        return "accepted", "Arduino started training"

    if result == 3:
        return "rejected", "Arduino rejected command"

    if result == 4:
        return "failed", "Arduino reported operation failed"

    if result != 2:
        return None

    inventory = tele_value(tele, "stored_profile_mask")
    mask = tele_value(tele, "selected_mask")
    bit = 1 << (record["arg"] - 1)

    if record["kind"] == "train":
        if inventory is None or not (inventory & bit):
            return "failed", "Trained model not verified in flash"

    if record["kind"] == "delete":
        if inventory is None or (inventory & bit):
            return "failed", "Model still listed in flash"

    if record["kind"] == "select":
        if mask != record["arg"]:
            return "failed", "Arduino selection does not match"

    return "confirmed", "Arduino confirmed operation"


def send_downlink(api_key, record):
    import grpc
    from chirpstack_api import api

    # A5 + command + argument + 16-bit sequence
    payload = bytes([
        0xA5,
        record["code"],
        record["arg"],
        (record["seq"] >> 8) & 255,
        record["seq"] & 255
    ])

    channel = grpc.insecure_channel(CS_SERVER)

    try:
        service = api.DeviceServiceStub(channel)
        request = api.EnqueueDeviceQueueItemRequest()

        request.queue_item.dev_eui = CS_DEV_EUI
        request.queue_item.f_port = 10
        request.queue_item.confirmed = False
        request.queue_item.data = payload

        # Prevent an old command being delivered much later.
        expiry = datetime.now(timezone.utc) + timedelta(minutes=5)
        request.queue_item.expires_at.FromDatetime(expiry)

        response = service.Enqueue(
            request,
            metadata=[("authorization", "Bearer " + api_key)],
            timeout=10
        )

        return response.id, payload.hex().upper()

    finally:
        channel.close()


def cancel_queue_item(api_key, record):
    """Flush only when the target is the sole item. Never flush other commands."""
    import grpc
    from chirpstack_api import api
    channel = grpc.insecure_channel(CS_SERVER)
    metadata = [("authorization", "Bearer " + api_key)]
    try:
        service = api.DeviceServiceStub(channel)
        items = service.GetQueue(api.GetDeviceQueueItemsRequest(dev_eui=CS_DEV_EUI),
                                 metadata=metadata, timeout=10).result
        target = record.get("queueItemId")
        if not target or not any(item.id == target for item in items):
            return False
        if len(items) != 1:
            raise ValueError("Other downlinks exist; refusing to flush queue")
        service.FlushQueue(api.FlushDeviceQueueRequest(dev_eui=CS_DEV_EUI),
                           metadata=metadata, timeout=10)
        return True
    finally:
        channel.close()


def request_cancel(db, record, api_key):
    # Persist intent before network calls. A crash must not replay an abort.
    record["cancelHandled"] = True
    record["message"] = "Cancellation requested; delivery may already be in progress"
    write_record(db, record)
    try:
        removed = cancel_queue_item(api_key, record)
        if record["kind"] != "train":
            record["message"] = ("Queue flushed; waiting for any in-flight acknowledgement"
                                 if removed else "Already sent or expired; cannot recall downlink")
            record["cancelRemoved"] = removed
            record["status"] = "cancelling"
        else:
            abort = {"code": 8, "arg": record["arg"],
                     "seq": secrets.randbelow(65535) + 1, "kind": "cancel"}
            abort["queuedAt"] = int(time.time() * 1000)
            record["abort"] = abort
            record["status"] = "cancelling"
            record["cancelRemoved"] = removed
            write_record(db, record)
            send_downlink(api_key, abort)
            record["message"] = "Abort training queued; waiting for Arduino"
    except Exception as error:
        record["message"] = "Cancellation not verified: " + str(error)[:150]
    write_record(db, record)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--live",
        action="store_true",
        help="Enable REAL ChirpStack downlinks"
    )
    parser.add_argument(
        "--check",
        action="store_true",
        help="Only check ThingsBoard v3 telemetry; send no commands"
    )
    args = parser.parse_args()

    print("=== CAPSTONE PROFILE BRIDGE ===")
    print("MODE:", "LIVE" if args.live else "SAFE TEST")
    print("Default mode sends NO downlinks.")

    token = getpass.getpass("ThingsBoard JWT: ").strip()
    if token.lower().startswith("bearer "):
        token = token[7:].strip()

    user = tb_request("/api/auth/user", token)
    print("ThingsBoard connected:", user.get("authority"))

    device_id = "YOUR_THINGSBOARD_DEVICE_ID"

    if args.check:
        tele, raw_data = get_telemetry(token, device_id, include_raw=True)
        print("\nRAW THINGSBOARD SOURCES (before filtering):")
        for source_key in (
            "data_packet_version", "packet_version",
            "data_profile_ack_seq", "profile_ack_seq",
            "data_stored_profile_mask", "stored_profile_mask",
        ):
            print(" ", source_key + ":", repr(raw_data.get(source_key)))
        print()
        reason = device_readiness_reason(tele)
        timestamp = tele_time(tele, "packet_version")
        print("V3 version:", tele_value(tele, "packet_version"))
        print("RAW packet_version:", repr(tele.get("packet_version")))
        print("V3-only evidence:", v3_evidence_reason(tele) or "VALID")
        print("V3 age_seconds:",
              round((time.time() * 1000 - timestamp) / 1000, 1)
              if timestamp else "missing")
        print("Found telemetry fields:", sorted(tele.keys()))
        print("RESULT:", "READY FOR PROFILE COMMANDS" if reason is None
              else "BLOCKED — " + reason)
        return

    api_key = ""
    if args.live:
        print("REAL DOWNLINKS ARE ENABLED")
        api_key = getpass.getpass("ChirpStack API key: ").strip()

        if api_key.lower().startswith("bearer "):
            api_key = api_key[7:].strip()
        if not api_key:
            raise ValueError("ChirpStack key required")

    db = init_database()

    # First launch ignores any command left in ThingsBoard.
    baseline_name = "initialized:" + device_id
    if not get_setting(db, baseline_name):
        old = get_command(token, device_id)
        if isinstance(old, dict) and old.get("id"):
            write_record(db, {
                "id": str(old["id"]),
                "kind": str(old.get("kind", "")),
                "status": "stale",
                "message": "Ignored command from before bridge startup"
            })
            print("Ignored old command:", old["id"])
        set_setting(db, baseline_name, "yes")

    print("Ready. Monitoring profile commands.")

    last_status = None

    try:
        while True:
            try:
                command = get_command(token, device_id)

                # Check previously queued requests.
                if args.live:
                    active = pending_records(db)
                    if active:
                        tele = get_telemetry(token, device_id)

                        for record in active:
                            outcome = check_ack(record, tele)
                            if record.get("abort"):
                                abort_outcome = check_ack(record["abort"], tele)
                                if abort_outcome:
                                    outcome = ("cancelled", "Arduino confirmed training aborted") if abort_outcome[0] == "confirmed" else ("uncertain", "Abort rejected: training may already have finished or never started; inspect inventory")
                            if record["status"] == "cancelling" and outcome and outcome[0] == "accepted":
                                outcome = None
                            if outcome:
                                status, message = outcome
                                record["status"] = status
                                record["message"] = message
                                write_record(db, record)

                            elif (
                                int(time.time() * 1000)
                                - record.get("queuedAt", 0)
                                > (12 if record["kind"] == "train" else 8)
                                  * 60000 + (300000 if record.get("abort") else 0)
                            ):
                                record["status"] = "uncertain" if record.get("cancelHandled") else "timeout"
                                record["message"] = ("Cancellation not verified; inspect Arduino inventory and selection" if record.get("cancelHandled") else "No matching Arduino confirmation")
                                write_record(db, record)

                if isinstance(command, dict) and command.get("id"):
                    command_id = str(command["id"])
                    record = read_record(db, command_id)

                    if record is None and command.get("cancelRequestedAt"):
                        record = {"id": command_id, "kind": str(command.get("kind", "")),
                                  "status": "cancelled", "message": "Cancelled before bridge dispatch"}
                        write_record(db, record)
                    if record is not None and args.live and command.get("cancelRequestedAt") and not record.get("cancelHandled") and record["status"] in ("queued", "accepted"):
                        request_cancel(db, record, api_key)
                    if record is None:
                        try:
                            kind, code, arg = encode_command(
                                command, device_id
                            )

                            record = {
                                "id": command_id,
                                "kind": kind,
                                "code": code,
                                "arg": arg,
                                "seq": secrets.randbelow(65535) + 1,
                                "status": "prepared",
                                "message": ""
                            }

                            print("NEW:", kind, arg)

                            if not args.live:
                                record["status"] = "simulated"
                                record["message"] = (
                                    "Safe test: no downlink sent"
                                )

                            elif pending_records(db):
                                record["status"] = "blocked"
                                record["message"] = (
                                    "Previous command still pending"
                                )
                                print("BLOCK REASON:", record["message"])

                            else:
                                tele = get_telemetry(token, device_id)
                                reason = device_readiness_reason(tele)
                                version = tele_value(tele, "packet_version")
                                version_ts = tele_time(tele, "packet_version")
                                age_s = (
                                    round((time.time() * 1000 - version_ts) / 1000, 1)
                                    if version_ts else None
                                )
                                print(
                                    "V3 CHECK:",
                                    "version=", version,
                                    "raw_version=", repr(tele.get("packet_version")),
                                    "v3_evidence=", v3_evidence_reason(tele) or "VALID",
                                    "age_seconds=", age_s,
                                    "telemetry_keys=", sorted(tele.keys()),
                                )

                                if reason is not None:
                                    record["status"] = "blocked"
                                    record["message"] = reason
                                    print("BLOCK REASON:", reason)

                                else:
                                    # Save before network call:
                                    # never blindly repeat destructive commands.
                                    record["status"] = "uncertain"
                                    record["message"] = (
                                        "Downlink attempt; result unknown"
                                    )
                                    write_record(db, record)

                                    try:
                                        queue_id, hex_value = send_downlink(
                                            api_key, record
                                        )
                                        record["status"] = "queued"
                                        record["queueItemId"] = queue_id
                                        record["queuedAt"] = int(
                                            time.time() * 1000
                                        )
                                        record["message"] = (
                                            "Queued in ChirpStack: "
                                            + hex_value
                                        )
                                        print("QUEUED:", hex_value)
                                    except Exception as error:
                                        record["message"] = (
                                            "Queue result uncertain: "
                                            + str(error)[:150]
                                        )

                        except (ValueError, KeyError, TypeError) as error:
                            record = {
                                "id": command_id,
                                "kind": str(command.get("kind")),
                                "status": "invalid",
                                "message": str(error)
                            }

                        write_record(db, record)

                    signature = (
                        record["id"],
                        record["status"],
                        record.get("message", "")
                    )

                    if signature != last_status:
                        save_status(token, device_id, record)
                        last_status = signature
                        print("STATUS:", record["status"])

                time.sleep(POLL_SECONDS)

            except urllib.error.HTTPError as error:
                print("ThingsBoard HTTP error:", error.code)
                if error.code == 401:
                    print("JWT expired. Restart with a fresh token.")
                    break
                time.sleep(POLL_SECONDS)

            except Exception as error:
                print("Bridge error:", error)
                time.sleep(POLL_SECONDS)

    except KeyboardInterrupt:
        print("Bridge stopped.")

    finally:
        db.close()


if __name__ == "__main__":
    main()
