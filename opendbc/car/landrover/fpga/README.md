# Defender direct-JTAG firmware assets

The default `defender.bin` and schema-2 `manifest.json` contain version
2.0.0/build 5: 1,456,984 bytes, offset 0, exclusive erase end 0x170000.
SHA-256: `93b2b6c2445df69e11a719d0d8100893a82e2a108ad1a9fe3185f621300b645d`.
Source: `faf833239bc8382bdade462ec0ba7224f360a521` (FPGA owner's local source,
not published). Build 5 uses CRC-qualified receive banks and banked logging
copies while retaining existing steering/HUD/relay, source4/5/6 and CAN/SPI
formats. Logging startup/cross-source interleaving can differ. Its identity is
`2F 02 00 00 05 00 00 00`. The new longitudinal request observation does not
enable operational acceleration/braking control.

The `build3/` directory preserves the previous BIN and manifest byte for byte:
2.0.0/build 3, 1,542,508 bytes, SHA-256
`6f9101d75a3f4114589ba00635d2236555443a3233709138882b49fa370ce49b`,
source `fe1d12378831a1622be7ae8d77bf904e0d5d10bd`. Its identity is
`2F 02 00 00 03 00 00 00`. Select build 3 explicitly in the Defender updater
to restore it; this erases and rewrites the single-image flash. There is no
automatic rollback or second boot slot. Build4 is replaced in the runtime
choices; previous images remain in source history/shared release archives.

Both releases target XA7S50/MT25QL128 and compressed SPIx4 boot. Each has an
independently approved host profile and erase region: build5 uses
`flexrayGateway-xa7s50-mt25ql128-build5-v1` / 0..0x170000; build3 retains
`flexrayGateway-xa7s50-mt25ql128-v1` / 0..0x180000 (exclusive ends).
The app pins each choice independently in its Land Rover `fpga/releases.py`;
it never trusts only the manifest's hash. Existing saved build4 choices resolve
to build5; saved build3 choices remain unchanged. Choosing a file never starts
programming. CAN identity is a board report, not cryptographic attestation or
proof that the binary matches the cited source. Actual programming, boot and
vehicle validation remain separate from host and FPGA build checks.

The host uses SHA-256 integrity verification without release signatures, as
requested on 2026-12-10. No public key, private key or signature is needed.
Expected image hash/version/build/size/source/part/range metadata is pinned in
host code independently of this manifest. Hashes detect changed bytes; they are
not publisher authentication or proof of correspondence to source code.

Board model `flexrayGateway` is the user-provided product identifier. PCB revision
is unknown and explicitly null; it is not inferred from the USB name. Target:
xa7s50csga324-1Q, MT25QL128/16 MiB, SPIx4 boot, 64 KiB erase sector.
`programmer_profile` selects the host's package-specific JTAG configuration.
`protocol_version` versions this profile metadata, not CAN diagnostics or SPI.

The host runtime tool/helper live in the app's
`openpilot/selfdrive/car/landrover/fpga/jtag_linux_arm64/`; opendbc keeps the
portable firmware bytes and pure checker. Schema 1 slot images and MCS are not
accepted. No A/B rollback or resume is added. The backend uses x1 flash writes,
separately from SPIx4 boot, and validates its configured target/erase region.
All physical program/Verify/reboot/relay/vehicle validation remains outstanding.
