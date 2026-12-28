import hashlib
import json
import tempfile
import unittest
from pathlib import Path

from opendbc.car.landrover.firmware_bundle import ASSET_NAMES, BUNDLE_DIR, SECTOR_BYTES, bundle_manifest, verify_bundle


class TestFirmwareBundle(unittest.TestCase):
  def test_delivered_build6_and_build13_assets_match_release_metadata(self):
    releases = ((BUNDLE_DIR, 6, 1460968, '27b2d23e017c3d4d175a5578bd6331f9b8cf3dd0',
                 '1f9c119464004828460cd3b141cb38f7d6ece7a4f27140709ae63287f688c370', 0x170000),
                (BUNDLE_DIR / 'build13-warning-adas-hold', 13, 1490908, 'f99ccab7acf53748765264efa22366eca084ecc4',
                 'f34ca0ca753477c064fb201e40e6cf7f9c7e9d2e97e17a40095b82470646c77f', 0x170000))
    for directory, build, size, commit, fingerprint, end in releases:
      with self.subTest(build=build):
        assets = verify_bundle(directory, fingerprint)
        release = bundle_manifest(assets)
        self.assertEqual((release['firmware_version'], release['build_id']), ('2.0.0', build))
        self.assertEqual(release['image_bytes'], len(assets[1]))
        self.assertEqual(len(assets[1]), size)
        self.assertEqual(release['source_commit'], commit)
        self.assertEqual(release['image_sha256'], fingerprint)
        self.assertEqual(release['write_region'], [0, end])
        self.assertEqual((size + SECTOR_BYTES - 1) // SECTOR_BYTES * SECTOR_BYTES, end)
        self.assertEqual((release['fpga_part'], release['flash_part'], release['boot_interface']),
                         ('xa7s50csga324-1Q', 'MT25QL128', 'SPIx4'))

  def setUp(self):
    temp_dir = tempfile.TemporaryDirectory()
    self.addCleanup(temp_dir.cleanup)
    self.bundle = Path(temp_dir.name)
    image = bytes(range(256)) * (SECTOR_BYTES // 256) + b"partial final sector"
    (self.bundle / "defender.bin").write_bytes(image)
    self.fingerprint = hashlib.sha256(image).hexdigest()
    self.manifest = {
      "schema_version": 2,
      "platform": "LANDROVER_DEFENDER_2023",
      "image_type": "jtag-flash-bin",
      "image_offset": 0,
      "flash_bytes": 16777216,
      "erase_sector_bytes": 65536,
      "flash_part": "MT25QL128",
      "boot_interface": "SPIx4",
      "write_region": [0, 4 * SECTOR_BYTES],
      "programmer_profile": "test-jtag",
      "board_model": "test-board",
      "board_revision": None,
      "flash_layout": "test-layout",
      "protocol_version": 1,
      "firmware_version": "1.2.0",
      "build_id": 1,
      "source_commit": "a" * 40,
      "image_bytes": len(image),
      "image_sha256": hashlib.sha256(image).hexdigest(),
      "sector_sha256": [hashlib.sha256(image[:SECTOR_BYTES]).hexdigest(), hashlib.sha256(image[SECTOR_BYTES:]).hexdigest()],
    }
    self._write_manifest()

  def _write_manifest(self, **overrides):
    raw = json.dumps(self.manifest | overrides).encode()
    (self.bundle / "manifest.json").write_bytes(raw)

  def test_verified_bundle_preserves_asset_bytes(self):
    assets = verify_bundle(self.bundle, self.fingerprint)
    self.assertEqual(assets, tuple((self.bundle / name).read_bytes() for name in ASSET_NAMES))

  def test_tampered_image_is_rejected(self):
    path = self.bundle / "defender.bin"
    image = path.read_bytes()
    path.write_bytes(bytes([image[0] ^ 1]) + image[1:])
    with self.assertRaisesRegex(ValueError, "SHA-256"):
      verify_bundle(self.bundle, self.fingerprint)

  def test_replaced_image_and_matching_manifest_cannot_self_approve(self):
    image = b"replacement"
    (self.bundle / "defender.bin").write_bytes(image)
    self._write_manifest(image_bytes=len(image), image_sha256=hashlib.sha256(image).hexdigest(),
                         sector_sha256=[hashlib.sha256(image).hexdigest()])
    with self.assertRaisesRegex(ValueError, "host-pinned"):
      verify_bundle(self.bundle, self.fingerprint)

  def test_incompatible_manifest_is_rejected(self):
    for overrides, error in (
      ({"schema_version": 1}, "schema"),
      ({"board_model": None}, "board_model"),
      ({"board_revision": False}, "board revision"),
      ({"image_offset": True}, "offset"),
      ({"image_offset": 4194304}, "offset"),
      ({"write_region": [0, SECTOR_BYTES]}, "range"),
      ({"write_region": [0, True]}, "range"),
      ({"write_region": [0, 65537]}, "range"),
      ({"flash_bytes": 33554432}, "capacity"),
      ({"flash_part": "MT25QL256"}, "MT25QL128"),
      ({"boot_interface": "SPIx1"}, "SPIx4"),
      ({"image_type": "spi-x4-slot-bin"}, "image type"),
      ({"programmer_profile": "../../arbitrary"}, "profile"),
      ({"platform": "RANGEROVER_VOGUE_2017"}, "platform"),
      ({"sector_sha256": []}, "sector"),
      ({"image_bytes": 16 * 1024 * 1024 + 1}, "image size"),
      ({"protocol_version": True}, "protocol"),
    ):
      with self.subTest(overrides=overrides):
        self._write_manifest(**overrides)
        with self.assertRaisesRegex(ValueError, error):
          verify_bundle(self.bundle, self.fingerprint)

  def test_missing_assets_are_rejected(self):
    for name in ASSET_NAMES:
      with self.subTest(name=name):
        path = self.bundle / name
        original = path.read_bytes()
        path.unlink()
        try:
          with self.assertRaisesRegex(FileNotFoundError, name):
            verify_bundle(self.bundle, self.fingerprint)
        finally:
          path.write_bytes(original)

  def test_unconfigured_image_hash_rejects_bundle(self):
    with self.assertRaisesRegex(ValueError, "SHA-256 is not configured"):
      verify_bundle(self.bundle, None)

  def test_duplicate_manifest_keys_rejected(self):
    path = self.bundle / "manifest.json"
    path.write_text('{"schema_version": 2, "schema_version": 2}')
    with self.assertRaisesRegex(ValueError, "Duplicate"):
      verify_bundle(self.bundle, self.fingerprint)

  def test_optional_sector_hashes_do_not_replace_full_pinned_hash(self):
    self.manifest.pop('sector_sha256')
    self._write_manifest()
    self.assertEqual(verify_bundle(self.bundle, self.fingerprint)[1], (self.bundle / 'defender.bin').read_bytes())
