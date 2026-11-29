"""Read the team's scenario JSON from a checkout or a GitHub branch ZIP."""
import json
from pathlib import Path
from zipfile import ZipFile

from task_manager.models import DeliveryRequest

PACKAGE = Path("ros2_ws/src/carehome_task_manager")
ROOM_COSTS = {"room_2": 10, "room_1": 2, "room_3": 5}
BLOCKED_ROOMS = {"care_home": (), "care_home_blocked": ("room_2",),
                 "care_home_all_blocked": tuple(ROOM_COSTS)}


def load(name, archive=None):
    relative = PACKAGE / "config/scenarios" / (name + ".json")
    if archive is None:
        path = Path(__file__).resolve().parents[1] / relative
        data = json.loads(path.read_text(encoding="utf-8"))
    else:
        with ZipFile(archive) as source:
            matches = [p for p in source.namelist()
                       if p == relative.as_posix() or p.endswith("/" + relative.as_posix())]
            if len(matches) != 1:
                raise ValueError(f"Expected exactly one {relative} in {archive}")
            data = json.loads(source.read(matches[0]))
    if data["scenario"] != name:
        raise ValueError(f"Scenario name differs from filename: {name}")
    if data.get("pending"):
        raise ValueError(f"{name}: {data['pending']}")
    if data["world"] not in BLOCKED_ROOMS:
        raise ValueError(f"Unsupported world: {data['world']}")
    requests = [DeliveryRequest(r["request_id"], r["destination_id"], r["priority"], r["send_at_s"])
                for r in data["requests"]]
    if not requests or len({r.request_id for r in requests}) != len(requests):
        raise ValueError("Expected nonempty requests with unique IDs")
    if any(r.destination_id not in ROOM_COSTS for r in requests):
        raise ValueError("Unknown mock room")
    return data, sorted(requests, key=lambda r: (r.created_at, r.request_id))
