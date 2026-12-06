# Test vectors

`protocol_v2.json` is a byte-for-byte copy of `test/vectors/protocol_v2.json` of the handheld
app (repository `DarmawanRobotics/DharmaController`, formerly `PashupatiController`), taken at
commit `0d656dfb2c3ad0106324a96dcbfc1255ab7405c1`. It holds one whole protocol v2 session with
fixed keys: the handshake, every datagram in both directions and the transport keys.

The bridge must produce and open these bytes exactly, or it does not speak the app's protocol.
`test/unit/test_vectors.py` pins the file's SHA-256, so an edit by hand fails the suite. Do not
format it: `.prettierignore` excludes it. To take a newer version, copy the file again from the
app and update the commit here and the hash in the test.
