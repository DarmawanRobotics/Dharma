# Changelog

All notable changes to dharma_bridge. Format: [Keep a Changelog](https://keepachangelog.com), versions
follow [SemVer](https://semver.org).

## [Unreleased]

### Added

- Package skeleton: manifests, the shared Dharma tooling (ruff, prettier, pre-commit, CI on
  Foxy, Humble and Jazzy) and the style test.
- Protocol v2 codec in `core/` (no ROS): constants (`types.py`), the 16-byte APCI with the
  counter bound, the ASDU with an exact length, and the elements (three float32, the test time,
  JSON objects with a size limit, stream segments). Tested against the app's test vectors, copied
  to `test/vectors/protocol_v2.json` with their origin and a pinned SHA-256.
- `core/crypto.py`: X25519 and ChaCha20-Poly1305 from pyca `cryptography` (rosdep key
  `python3-cryptography`), SHA-256, HMAC and Noise's HKDF from the standard library. A shared
  secret of all zero bytes (a point of low order) gives no secret. Checked with the RFC 7748
  and RFC 8439 vectors.
- `core/noise.py`: the `Noise_NNpsk0_25519_ChaChaPoly_SHA256` responder with the prologue
  `pashupati-teleop-v2` plus the 16 APCI bytes of the request, and an initiator for tests. It
  answers the vectors' request with their answer and keys; another key, another session number,
  a changed byte or a point of low order gives no answer.
- `core/replay.py` and `core/channel.py`: the sealed transport of one session. The nonce is the
  APCI counter and the associated data the 16 APCI bytes; a received APDU is taken when its
  session matches, its counter is fresh in a 1,024-counter window and its tag opens, and only
  then marked. Sending stops with an error before the counter reaches 2^63.
