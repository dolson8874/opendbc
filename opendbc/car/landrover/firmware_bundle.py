"""Defender direct-JTAG release verification. No device or openpilot dependency."""
import hashlib
import json
import re
from pathlib import Path

from opendbc.car.landrover.values import CAR

BUNDLE_DIR = Path(__file__).resolve().parent / "fpga"
ASSET_NAMES = ("manifest.json", "defender.bin")
SECTOR_BYTES = 64 * 1024
MAX_IMAGE_BYTES = 16 * 1024 * 1024


def read_limited(path: Path, limit: int) -> bytes:
  with path.open("rb") as f:
    data = f.read(limit + 1)
  if not data or len(data) > limit:
    raise ValueError(f"Invalid FPGA bundle file length: {path.name}")
  return data


def _uint(value, maximum: int) -> bool:
  return type(value) is int and 0 <= value <= maximum


def _validate_manifest(raw: bytes) -> dict:
  def unique_pairs(pairs):
    result = {}
    for key, value in pairs:
      if key in result:
        raise ValueError("Duplicate FPGA manifest key")
      result[key] = value
    return result
  manifest = json.loads(raw, object_pairs_hook=unique_pairs)
  if (not isinstance(manifest, dict) or not _uint(manifest.get("schema_version"), 2) or manifest["schema_version"] != 2
      or manifest.get("platform") != CAR.LANDROVER_DEFENDER_2023 or manifest.get("image_type") != "jtag-flash-bin"):
    raise ValueError("Unsupported FPGA bundle schema, platform, or image type")

  for field in ("board_model", "flash_layout"):
    value = manifest.get(field)
    if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,64}", value):
      raise ValueError(f"Invalid FPGA bundle {field}")

  revision = manifest.get("board_revision")
  if revision is not None and (not isinstance(revision, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,64}", revision)):
    raise ValueError("Invalid FPGA board revision")
  version = manifest.get("firmware_version")
  if (not isinstance(version, str) or not re.fullmatch(r"[0-9]{1,3}(\.[0-9]{1,3}){2}", version)
      or any(int(part) > 255 for part in version.split("."))):
    raise ValueError("Invalid FPGA firmware version")
  if (not _uint(manifest.get("build_id"), 0xffffffff) or not _uint(manifest.get("protocol_version"), 0xffff)
      or manifest["protocol_version"] == 0):
    raise ValueError("Invalid FPGA build ID or update protocol version")
  commit = manifest.get("source_commit")
  if not isinstance(commit, str) or not re.fullmatch(r"[0-9a-f]{40}", commit):
    raise ValueError("Invalid FPGA source commit")
  if not _uint(manifest.get("image_bytes"), MAX_IMAGE_BYTES) or manifest["image_bytes"] == 0:
    raise ValueError("Invalid FPGA image size")
  if (manifest.get("image_offset") != 0 or type(manifest["image_offset"]) is not int
      or manifest.get("flash_bytes") != MAX_IMAGE_BYTES or type(manifest["flash_bytes"]) is not int
      or manifest.get("erase_sector_bytes") != SECTOR_BYTES or type(manifest["erase_sector_bytes"]) is not int):
    raise ValueError("Unsupported FPGA flash offset, capacity or erase sector")
  if manifest.get("flash_part") != "MT25QL128" or manifest.get("boot_interface") != "SPIx4":
    raise ValueError("Expected MT25QL128 flash and an SPIx4 boot image")
  # The declared region is also checked against an independently approved board profile.
  region = manifest.get("write_region")
  end = (manifest["image_bytes"] + SECTOR_BYTES - 1) // SECTOR_BYTES * SECTOR_BYTES
  if (not isinstance(region, list) or len(region) != 2 or not all(_uint(v, MAX_IMAGE_BYTES) for v in region)
      or region[0] != 0 or region[1] % SECTOR_BYTES or not end <= region[1] <= MAX_IMAGE_BYTES):
    raise ValueError("FPGA erase range exceeds the approved write region")
  profile = manifest.get("programmer_profile")
  if not isinstance(profile, str) or not re.fullmatch(r"[A-Za-z0-9._-]{1,64}", profile):
    raise ValueError("Invalid FPGA programmer profile")
  return manifest


def verify_bundle(directory: Path, trusted_image_sha256: str | None) -> tuple[bytes, bytes]:
  """Check file integrity against a host-pinned SHA-256, without release signatures.

  The expected hash must come from the approved host release, never only from
  the neighboring manifest. This is not signing-key or publisher authentication.
  """
  if not isinstance(trusted_image_sha256, str) or not re.fullmatch(r"[0-9a-f]{64}", trusted_image_sha256):
    raise ValueError("Defender FPGA expected image SHA-256 is not configured")
  raw = read_limited(directory / "manifest.json", 64 * 1024)
  manifest = _validate_manifest(raw)
  image = read_limited(directory / "defender.bin", manifest["image_bytes"])
  if len(image) != manifest["image_bytes"] or hashlib.sha256(image).hexdigest() != manifest.get("image_sha256"):
    raise ValueError("FPGA image size or SHA-256 mismatch")

  if hashlib.sha256(image).hexdigest() != trusted_image_sha256:
    raise ValueError("FPGA image does not match the host-pinned SHA-256")
  if "sector_sha256" in manifest:
    hashes = [hashlib.sha256(image[i:i + SECTOR_BYTES]).hexdigest() for i in range(0, len(image), SECTOR_BYTES)]
    if hashes != manifest["sector_sha256"]:
      raise ValueError("FPGA image sector SHA-256 mismatch")
  return raw, image


def bundle_manifest(assets: tuple[bytes, bytes]) -> dict:
  """Return metadata from an already verified bundle; not an authentication API."""
  return _validate_manifest(assets[0])
