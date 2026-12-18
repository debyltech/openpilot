import base64
import hashlib
import io
import json
import os
import subprocess
import tarfile
from types import SimpleNamespace

import pytest
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from openpilot.cereal import log
from openpilot.common.params import Params
from openpilot.system.dbt_addon import fetcherd as F

COMPILE_OK = "import pathlib\ndef main():\n  (pathlib.Path(__file__).parent / 'compiled').write_text('ok')\n"
COMPILE_FAIL = "def main():\n  raise SystemExit(1)\n"


class Response:
  def __init__(self, status: int, body: bytes = b""):
    self.status_code, self.content = status, body

  def json(self):
    return json.loads(self.content)

  def iter_content(self, n):
    return (self.content[i:i + n] for i in range(0, len(self.content), n))


class Server:
  """CloudFront and the dbt-speedsign model-key route, as the car sees them."""
  def __init__(self):
    self.signer = Ed25519PrivateKey.generate()
    self.files: dict[str, bytes] = {}
    self.keys: dict[str, bytes] = {}
    self.key_requests = 0

  def publish(self, version: str, compile_src: str = COMPILE_OK, python: str = F.PYTHON, tamper=None):
    key = os.urandom(32)
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz") as tar:
      for name, data in (("dbt_speedsign/__init__.py", b""), ("dbt_speedsign/compile_model.py", compile_src.encode()),
                         ("LICENSE", b"licence"), ("VERSION", f"{version}\n".encode())):
        info = tarfile.TarInfo(name)
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    nonce = os.urandom(12)
    blob = F.MAGIC + nonce + AESGCM(key).encrypt(nonce, buf.getvalue(), F.MAGIC + version.encode())
    m = {"name": "dbt-speedsign", "version": version, "file": f"dbt-speedsign-v{version}.dbs", "size": len(blob),
         "sha256": hashlib.sha256(blob).hexdigest(), "python": python, "released": "2026-12-16T00:00:00Z"}
    sig = base64.b64encode(self.signer.sign(F.manifest_bytes(m))).decode()
    if tamper:
      blob, m, sig = tamper(blob, m, sig)
    self.files[m["file"]] = blob
    self.files["latest.json"] = json.dumps({"manifest": m, "sig": sig}).encode()
    self.keys[version] = key

  def get(self, url, **kw):
    name = url.rsplit("/", 1)[-1]
    return Response(200, self.files[name]) if name in self.files else Response(404)

  def post(self, url, data, headers, **kw):
    assert url == F.API + "/v1/model-key"
    self.key_requests += 1
    car = serialization.load_der_public_key(base64.b64decode(headers["X-Dbt-Key"]))
    car.verify(base64.b64decode(headers["X-Dbt-Signature"]), f"POST\n/v1/model-key\n{headers['X-Dbt-Time']}\n".encode() + data,
               ec.ECDSA(hashes.SHA256()))
    self.last_body = json.loads(data)
    version = self.last_body["version"]
    if version not in self.keys:
      return Response(404, b'{"error":"no_version"}')
    eph = ec.generate_private_key(ec.SECP256R1())  # what debyltech-api's wrap() does
    kek = HKDF(hashes.SHA256(), 32, None, f"dbt-speedsign model key v1|{version}".encode()).derive(eph.exchange(ec.ECDH(), car))
    nonce = os.urandom(12)
    point = eph.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)
    body = {"version": version, "ephemeral": base64.b64encode(point).decode(), "nonce": base64.b64encode(nonce).decode(),
            "wrapped": base64.b64encode(AESGCM(kek).encrypt(nonce, self.keys[version], f"dbt-speedsign/{version}".encode())).decode()}
    return Response(200, json.dumps(body).encode())


@pytest.fixture
def server(tmp_path, monkeypatch):
  s = Server()
  monkeypatch.setattr(F, "ROOT", tmp_path / "dbt-speedsign")
  monkeypatch.setattr(F, "CAR_KEY", tmp_path / "car" / "key.pem")
  monkeypatch.setattr(F, "PUBLIC_KEY", base64.b64encode(s.signer.public_key().public_bytes(
    serialization.Encoding.Raw, serialization.PublicFormat.Raw)).decode())
  monkeypatch.setattr(F, "requests", SimpleNamespace(get=s.get, post=s.post))
  return s


def current(root):
  return os.readlink(root / "current") if (root / "current").is_symlink() else None


def test_installs_a_new_version(server):
  server.publish("1.0.0")
  assert F.update() == "1.0.0"
  release = F.ROOT / "1.0.0"
  assert current(F.ROOT) == "1.0.0" and F.installed() == "1.0.0"
  assert (release / "dbt_speedsign" / "compiled").read_text() == "ok"  # compiled before current moved
  assert bytes.fromhex((release / ".key").read_text()) == server.keys["1.0.0"]
  assert (release / ".key").stat().st_mode & 0o777 == 0o600
  assert F.CAR_KEY.exists()
  assert F.update() is None and server.key_requests == 1  # same version: nothing fetched


def test_newer_rolls_forward_and_keeps_one_for_rollback(server):
  for v in ("1.0.0", "1.0.1", "1.1.0"):
    server.publish(v)
    assert F.update() == v
  assert current(F.ROOT) == "1.1.0"
  assert sorted(p.name for p in F.ROOT.iterdir()) == ["1.0.1", "1.1.0", "current"]


def test_older_or_other_python_is_skipped(server):
  server.publish("1.1.0")
  F.update()
  server.publish("1.0.9")
  assert F.update() is None
  server.publish("2.0.0", python="cp311-x86_64")
  assert F.update() is None
  assert current(F.ROOT) == "1.1.0"


@pytest.mark.parametrize("tamper", [
  lambda b, m, s: (b, m | {"version": "9.0.0"}, s),             # manifest changed after signing
  lambda b, m, s: (b, m, base64.b64encode(bytes(64)).decode()),  # bad signature
  lambda b, m, s: (b[:-1] + bytes([b[-1] ^ 1]), m, s),           # package changed: hash
])
def test_tampered_release_changes_nothing(server, tamper):
  server.publish("1.0.0")
  F.update()
  server.publish("1.0.1", tamper=tamper)
  with pytest.raises((InvalidSignature, F.Refused)):
    F.update()
  assert current(F.ROOT) == "1.0.0"
  assert sorted(p.name for p in F.ROOT.iterdir()) == ["1.0.0", "current"]


def test_failed_compile_keeps_the_running_version(server):
  server.publish("1.0.0")
  F.update()
  server.publish("1.0.1", compile_src=COMPILE_FAIL)
  with pytest.raises(subprocess.CalledProcessError):
    F.update()
  assert current(F.ROOT) == "1.0.0"
  assert sorted(p.name for p in F.ROOT.iterdir()) == ["1.0.0", "current"]


def test_refused_key_installs_nothing(server):
  server.publish("1.0.0")
  del server.keys["1.0.0"]
  with pytest.raises(F.Refused):
    F.update()
  assert current(F.ROOT) is None


def test_only_with_sharing_on_unmetered_wifi(monkeypatch):
  monkeypatch.setattr(F, "system_time_valid", lambda: True)
  params = Params()
  wifi, cell = log.DeviceState.NetworkType.wifi, log.DeviceState.NetworkType.cell4G
  for share, net, metered, ok in ((True, wifi, False, True), (False, wifi, False, False), (True, wifi, True, False), (True, cell, False, False)):
    params.put_bool("NAPShareSigns", share, block=True)
    assert F.may_fetch(SimpleNamespace(networkType=net, networkMetered=metered), params) is ok
  monkeypatch.setattr(F, "system_time_valid", lambda: False)
  params.put_bool("NAPShareSigns", True, block=True)
  assert not F.may_fetch(SimpleNamespace(networkType=wifi, networkMetered=False), params)


def test_key_request_names_the_fork(server):
  params = Params()
  params.put("GitRemote", "https://github.com/debyltech/openpilot.git")
  params.put("GitBranch", "release-staging")
  params.put("GitCommit", "ae6b1af26d6e2344afac3c8f1c9965d0885fde94")
  server.publish("1.0.0")
  F.update()
  assert {k: server.last_body[k] for k in ("remote", "branch", "commit")} == \
    {"remote": "https://github.com/debyltech/openpilot.git", "branch": "release-staging", "commit": "ae6b1af26d6e2344afac3c8f1c9965d0885fde94"}
