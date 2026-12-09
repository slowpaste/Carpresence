"""Relay MapStore (relay/relay.py): the truck's lasting map copies, sent in chunks in the phone's stream.
Run: python3 tests/relay_maps_test.py"""
import sys, json, base64, tempfile, os
from pathlib import Path
sys.path.insert(0, "relay")
os.environ["RELAY_DATA"] = tempfile.mkdtemp()
import relay as R
root = Path(tempfile.mkdtemp())
ms = R.MapStore(root)
def chunks(mid, body, n=3):
    sz = -(-len(body) // n)
    return [{"type": "lasting_map_chunk", "source": "truck", "id": mid, "k": k, "n": n, "size": len(body),
             "b64": base64.b64encode(body[k*sz:(k+1)*sz]).decode(), **({"meta": {"sessions": 2}, "saved": 5} if k == 0 else {})} for k in range(n)]
body = b"LMP1" + os.urandom(1000)
cs = chunks("1-100", body)
assert ms.chunk(cs[2], now=1000) is None and ms.chunk(cs[0], now=1000) is None and ms.chunk(cs[0], now=1000) is None
e = ms.chunk(cs[1], now=1000); assert e and e["bytes"] == len(body) and e["meta"] == {"sessions": 2}, e
assert ms.chunk(cs[1]) is None   # a second operator's copy
assert (root / "truck" / "1-100.lmp").read_bytes() == body
# the version cap, the listing, a fetch
for v in range(2, 14):
    for c in chunks(f"{v}-1", b"LMP1" + bytes([v]) * 50): ms.chunk(c, now=1000 + v)
lst = ms.entries("truck"); assert len(lst) == 10 and lst[0]["id"] == "13-1", [x["id"] for x in lst]
st, ct, out = ms.http("GET", "/api/maps", {"kind": "browser"}); assert st.startswith("200") and len(json.loads(out)["truck"]) == 10
st, ct, out = ms.http("GET", "/api/maps/truck/13-1", {"kind": "browser"}); assert out == b"LMP1" + bytes([13]) * 50
assert ms.http("GET", "/api/maps/truck/13-1", {"kind": "guest"})[0].startswith("403")
assert ms.http("GET", "/api/maps/../x", {"kind": "browser"})[0].startswith("404")
# bad chunks
assert ms.chunk({"source": "../x", "id": "1", "k": 0, "n": 1, "size": 4, "b64": "TE1QMQ=="}) is None
# sent gzip'd (as brain.js does)
import gzip
gz = gzip.compress(b"LMP1" + b"z" * 5000)
e = None
for c in chunks("30-1", gz, 2): e = ms.chunk(c) or e
assert e and e["bytes"] == 5004 and (root / "truck" / "30-1.lmp").read_bytes().startswith(b"LMP1zz"), e
# intercepted from the phone's stream, never forwarded
rl = R.Relay(); rl.maps = ms
sent = []
class P:
    def send(self, *a, **k): sent.append(a)
rl.operators[1] = P()
for c in chunks("20-1", b"LMP1xyz", 1):
    rl.from_phone_text(json.dumps({"to": 0, "m": json.dumps(c)}).encode())
assert not sent and (root / "truck" / "20-1.lmp").exists()
rl.from_phone_text(json.dumps({"to": 0, "m": json.dumps({"type": "brain_state"})}).encode()); assert len(sent) == 1
print("maps ok")
