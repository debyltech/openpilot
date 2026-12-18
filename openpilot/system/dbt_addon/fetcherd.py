#!/usr/bin/env python3
"""fetcherd: installs and updates de Byl Technologies' sign reader (the private dbt-speedsign add-on) while parked.

Only with "share sign pictures" on (NAPShareSigns), on unmetered Wi-Fi with a valid clock: nothing is sent before that yes.
  1. latest.json from CloudFront, its Ed25519 signature checked against PUBLIC_KEY; skipped unless newer and built for this Python
  2. the package (.dbs), its size and SHA-256 checked against the signed manifest
  3. its key from the dbt-speedsign service (POST /v1/model-key, signed with the car's key in /data/dbt-speedsign-car/key.pem, as signuploadd),
     wrapped for this car: P-256 ECDH with the server's ephemeral key, HKDF-SHA256, AES-256-GCM
  4. decrypted and unpacked to ROOT/<version>, the key kept there as .key (mode 600; the weights and compiled nets stay sealed
     with it), the nets compiled, and only then ROOT/current points at it. The previous version stays for a rollback.
Anything that fails leaves `current` alone. launch_chffrplus.sh puts `current` on PYTHONPATH at boot, so a new version runs
after the next start. Never log keys, the car's code or the server's answers.
"""
import base64
import hashlib
import io
import json
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import time
from pathlib import Path

import requests
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
from cryptography.hazmat.primitives.kdf.hkdf import HKDF

from openpilot.cereal import log, messaging
from openpilot.common.basedir import BASEDIR
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid
from openpilot.common.utils import atomic_write

URL = os.getenv("DBT_SPEEDSIGN_URL", "https://firmware.debyltech.com/dbt-speedsign")
# the dbt-speedsign service (debyltech-api cmd/dbt-speedsign) for this branch, as the add-on's sharing.API
STAGING_API, RELEASE_API = "https://6bmv7g8q13.execute-api.us-east-1.amazonaws.com", "https://8ba4mtvcff.execute-api.us-east-1.amazonaws.com"
API = os.getenv("DBT_SPEEDSIGN_API", RELEASE_API if Params().get("GitBranch") == "release" else STAGING_API)
PUBLIC_KEY = "iW73mmKrfJqSc9nBZ85kcTC+eh5jdhaHrk6dapuf4ko="  # Ed25519, raw: signs latest.json (its private half is a CI secret)
ROOT = Path("/data/dbt-speedsign")
CAR_KEY = Path("/data/dbt-speedsign-car/key.pem")
MAGIC = b"DBS1"
PYTHON = f"cp{sys.version_info.major}{sys.version_info.minor}-{platform.machine()}"
MAX_SIZE = 300_000_000
CHECK_EVERY, RETRY = 6 * 3600, 3600  # s
COMPILE_TIMEOUT = 900  # s; ~70 s on a comma 4


class Refused(Exception):
  pass


def manifest_bytes(m: dict) -> bytes:
  return json.dumps(m, sort_keys=True, separators=(",", ":")).encode()


def vtuple(v: str) -> tuple[int, ...]:
  return tuple(int(x) for x in v.split("."))


def installed() -> str | None:
  try:
    return (ROOT / "current" / "VERSION").read_text().strip()
  except OSError:
    return None


def may_fetch(ds, params: Params) -> bool:
  return params.get_bool("NAPShareSigns") and ds.networkType == log.DeviceState.NetworkType.wifi and \
    not ds.networkMetered and system_time_valid()


def get(url: str) -> requests.Response:
  r = requests.get(url, timeout=30, stream=True)
  if r.status_code != 200:
    raise Refused(f"GET {url.rsplit('/', 1)[-1]}: {r.status_code}")
  return r


def latest() -> dict:
  """The signed manifest, checked."""
  doc = get(f"{URL}/latest.json").json()
  m = doc["manifest"]
  Ed25519PublicKey.from_public_bytes(base64.b64decode(PUBLIC_KEY)).verify(base64.b64decode(doc["sig"]), manifest_bytes(m))
  return m


def download(m: dict) -> bytes:
  if m["size"] > MAX_SIZE:
    raise Refused("too big")
  buf = io.BytesIO()
  for chunk in get(f"{URL}/{m['file']}").iter_content(1 << 20):
    buf.write(chunk)
    if buf.tell() > m["size"]:
      break
  blob = buf.getvalue()
  if len(blob) != m["size"] or hashlib.sha256(blob).hexdigest() != m["sha256"]:
    raise Refused("hash")
  return blob


def car_key() -> ec.EllipticCurvePrivateKey:
  """The car's key, shared with signuploadd (which makes it the same way, and deletes it with "delete my pictures")."""
  try:
    return serialization.load_pem_private_key(CAR_KEY.read_bytes(), None)
  except (FileNotFoundError, ValueError):
    key = ec.generate_private_key(ec.SECP256R1())
    CAR_KEY.parent.mkdir(parents=True, exist_ok=True)
    with atomic_write(str(CAR_KEY), 'wb', overwrite=True) as f:  # made with mode 600
      f.write(key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8, serialization.NoEncryption()))
      f.flush()
      os.fsync(f.fileno())
    return key


def signed_post(key: ec.EllipticCurvePrivateKey, path: str, body: bytes) -> requests.Response:
  now = int(time.time())  # noqa: TID251  the server needs the date
  signature = key.sign(f"POST\n{path}\n{now}\n".encode() + body, ec.ECDSA(hashes.SHA256()))
  der = key.public_key().public_bytes(serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo)
  headers = {"X-Dbt-Key": base64.b64encode(der).decode(), "X-Dbt-Time": str(now), "X-Dbt-Signature": base64.b64encode(signature).decode(),
             "Content-Type": "application/json"}
  return requests.post(API + path, data=body, headers=headers, timeout=30, allow_redirects=False)


def unwrap(key: ec.EllipticCurvePrivateKey, version: str, mk: dict) -> bytes:
  server = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), base64.b64decode(mk["ephemeral"]))
  kek = HKDF(hashes.SHA256(), 32, None, f"dbt-speedsign model key v1|{version}".encode()).derive(key.exchange(ec.ECDH(), server))
  return AESGCM(kek).decrypt(base64.b64decode(mk["nonce"]), base64.b64decode(mk["wrapped"]), f"dbt-speedsign/{version}".encode())


def package_key(version: str) -> bytes:
  key = car_key()
  params = Params()  # which fork this is: the service hands keys out to ours and flags the rest for a look
  r = signed_post(key, "/v1/model-key", json.dumps({"version": version, "remote": params.get("GitRemote") or "",
                                                     "branch": params.get("GitBranch") or "", "commit": params.get("GitCommit") or ""}).encode())
  if r.status_code != 200:
    raise Refused(f"model-key: {r.status_code}")
  mk = r.json()
  if mk.get("version") != version:
    raise Refused("model-key: version")
  return unwrap(key, version, mk)


def compile_nets(release: Path) -> None:
  """In a child, so the add-on's own Python is what runs. The manager stops us when the car starts: the child goes with us."""
  env = dict(os.environ, PYTHONPATH=f"{BASEDIR}:{release}")
  subprocess.run([sys.executable, "-c", "from dbt_speedsign.compile_model import main; main()"], env=env, cwd=BASEDIR,
                 check=True, timeout=COMPILE_TIMEOUT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def install(m: dict, blob: bytes, key: bytes) -> None:
  version = m["version"]
  if not blob.startswith(MAGIC):
    raise Refused("magic")
  tgz = AESGCM(key).decrypt(blob[4:16], blob[16:], MAGIC + version.encode())
  ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
  tmp = ROOT / f".{version}.tmp"
  shutil.rmtree(tmp, ignore_errors=True)
  tmp.mkdir(mode=0o700)
  try:
    with tarfile.open(fileobj=io.BytesIO(tgz)) as tar:
      tar.extractall(tmp, filter="data")  # nothing outside tmp, no links out, no device files
    if (tmp / "VERSION").read_text().strip() != version:
      raise Refused("VERSION")
    fd = os.open(tmp / ".key", os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "w") as f:
      f.write(key.hex())
    compile_nets(tmp)
    shutil.rmtree(ROOT / version, ignore_errors=True)
    os.replace(tmp, ROOT / version)
  finally:
    shutil.rmtree(tmp, ignore_errors=True)

  previous = os.readlink(ROOT / "current") if (ROOT / "current").is_symlink() else None
  link = ROOT / ".current.tmp"
  link.unlink(missing_ok=True)
  link.symlink_to(version)
  os.replace(link, ROOT / "current")
  for p in ROOT.iterdir():  # keep this one and the one before, for a rollback
    if p.is_dir() and not p.is_symlink() and p.name not in (version, previous):
      shutil.rmtree(p, ignore_errors=True)


def update() -> str | None:
  """One check. Returns the version installed, None when there was nothing to do. Raises when it failed."""
  m = latest()
  have = installed()
  if m.get("python") != PYTHON or (have is not None and vtuple(m["version"]) <= vtuple(have)):
    return None
  blob = download(m)
  install(m, blob, package_key(m["version"]))
  return m["version"]


def main():
  params, sm = Params(), messaging.SubMaster(['deviceState'])
  due = 0.
  while True:
    sm.update(0)
    if time.monotonic() >= due and sm.seen['deviceState'] and may_fetch(sm['deviceState'], params):
      try:
        if (version := update()) is not None:
          cloudlog.warning(f"fetcherd: installed {version}, runs after the next start")
        due = time.monotonic() + CHECK_EVERY
      except Exception as e:
        cloudlog.warning(f"fetcherd: failed, {type(e).__name__}: {e if isinstance(e, Refused) else ''}")
        due = time.monotonic() + RETRY
    time.sleep(10)


if __name__ == "__main__":
  main()
