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
- `core/link.py`: the robot's end of the session, without sockets. A handshake that
  authenticates makes a waiting channel (at most 8, 10 s each, the same request gets the same
  answer); another key or version gets the unsealed reject. A channel becomes the live session
  only with a session open carrying the password (compared in constant time); a wrong one is
  `denied`, another IP address while the driver was heard in the last 3 s is `busy`, the same IP
  address replaces its session. The live session ends after 3 s without an authentic APDU, on a
  STOPDT act, or when the node ends it. ASDUs for another station are dropped and counted and do
  not keep the session alive; only activations are taken. New key agreements are limited to one
  per IP address every 0.2 s. An APDU below the highest counter is taken only while the first
  higher counter is younger than 0.25 s, so a held-back command does not stay valid for 1,024
  counters.
- `core/key.py`: the key as 64 hex digits, spaces and colons allowed.
- `core/handheld.py`: a minimal handheld built from `core/` for the tests and tools.
