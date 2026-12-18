# Defender direct-JTAG firmware assets

The supplied Defender firmware is included as `defender.bin` with a schema-2
`manifest.json`: version 2.0.0/build 3, 1,542,508 bytes, offset 0 and erase end
0x180000. The expected full-image SHA-256 is
`6f9101d75a3f4114589ba00635d2236555443a3233709138882b49fa370ce49b`.
Build 3 preserves the H/display-unit pairing in CAN1 0x1FB format 1. It
invalidates expired HUD commands after the existing nominal 200 ms watchdog
and returns CAN-origin lane overrides to the original data. Fresh standby HUD,
first recovery and in-progress payload/CRC completion are preserved. It reports
identity `2F 02 00 00 03 00 00 00`; external board I/O remains unvalidated.
Source commit: `fe1d12378831a1622be7ae8d77bf904e0d5d10bd` (local to the FPGA
build owner, not published). The shared build3 delivery provides the image and
provenance; its manual build number is not a source or binary attestation.
The compatible host and actual Panda firmware must be installed first. The
earlier build 0, build 1 and build 2 images are preserved in the shared firmware delivery for recovery.
Local integration checks and actual C3 programming/hardware validation are
recorded separately; the image is not evidence of a tested vehicle setup.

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
