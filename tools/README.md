# Offline FastCon key sweep

`python3 tools/key_sweep.py capture.txt` searches the 10,000 four-ASCII-digit
keys. It reads a file only: no Bluetooth, network, transmit, or light operation.
On a unique match **with a decodable type-3 status**, stdout contains the uppercase
eight-hex key once (for example, the synthetic key `31323334`). A checksum-only
singleton instead prints `PROVISIONAL — confirm via Identify: ` followed by the
key once. Both exit zero: neither is cryptographic proof. An ambiguous capture prints
all candidate keys as a set, labels the ambiguity on stderr, and exits nonzero. No match,
invalid input, or insufficient evidence also exits nonzero.

## Capture format

Provide one advertisement per line: space-separated hex bytes beginning with
`F0 FF`, followed by a whitened RF tail of any supported command length or a
16-byte unwrapped heartbeat body. The six-byte RF prefix and two-byte RF CRC
are not part of the command body; checksum validation uses the actual data
length between the header and CRC. Sniffer lines containing `mfg(N):` are accepted as well as bare
hex lines. Blank lines and lines starting with `#` are ignored. Only keyed type-5
control and type-3 status frames belong in this file; exclude factory WAKE,
SET_KEY, unrelated devices and frames under other keys. Do not mix key epochs.
The RF prefix is checked; RF CRC is not checked, so discard damaged captures.

At least two distinct `(type, sequence)` pairs are required; repeated copies and
same-sequence relays do not satisfy this threshold. Distinct pairs are only a
necessary heuristic, not proof of independent transmissions: the operator must
capture independently originated frames. Every included frame must close its
checksum, so damaged or unrelated frames can cause no match.

The tool checks the entire decrypted data region, not the first prefix whose
checksum happens to close. Trailing zero bytes can make several lengths close.
The checksum covers the plaintext header and payload, not just the key. It is
additive, not authentication: checksum closures are correlated across frames and
collision probabilities are not reliably independent. In particular, a relay may
re-echo ciphertext whose checksum also closes under a different key. More frames
alone do not prove the key.

## Safe key and status ladder

In this repository the controller's `generate_command` places the fourth mesh
key byte in the header, which is XORed with the factory key `5E367BC4`; it is
therefore visible. Because a capture does not establish a frame's origin, the
sweep does not assume all type-5 frames came directly from the controller. If
**every type-5 frame** in the file is independently known to be a direct
controller transmission, add `--controller-controls` to apply that prefilter.
The default always sweeps all 10,000 keys; that is cheap enough that the flag is
only a convenience. If the filtered set is empty, the tool warns that the origin
assertion was not corroborated and automatically reports the full-sweep result.
A nonempty filtered set does not itself prove the origin assertion was true.
Never assert this for relayed or unknown-origin controls. The prefilter does not
apply to heartbeat frames: the component also accepts a heartbeat whose header
byte is the light ID rather than the fourth key byte.

When a type-3 status is present, every candidate must decode it to the status
layout accepted by the component: header, checksum, opcode, nonzero light ID,
and safe-key/light-ID check. The component currently recognizes the state
opcodes used by its synthetic state-bearing status vectors; this check is not
proof that every physical status format is recognized. A status may resolve
some collisions but is not cryptographic authentication. Without a conclusive
status, the tool reports the candidate set rather than choosing among ties.

**Confirm separately:** after selecting a candidate, enter it through the
controller's normal configuration and use its manual Identify/visible control
on the intended individual light. Observe that specific light, not a relay or
another bulb. This is a separate operator action; this tool never sends it.
Avoid group or all-lights commands. A unique output is still a hypothesis until
independently confirmed, and an unintended light may react to a colliding key.
Keys outside the four-digit ASCII space cannot be recovered by this tool.

## Framing provenance

The LFSR inverter is ported from AdysTech/br-mesh-controller's
`tools/decode_fastcon.py` (MIT; see `LICENSE-AdysTech`). It restores the 15
stripped preamble bytes, applies the seed, and extracts the body. The header is
factory-XORed; the data is XORed with the candidate mesh key. Compare this
repository's `components/fastcon/protocol.cpp` and `fastcon_controller.cpp` for
framing and checksum behavior. Capture files and recovered keys are sensitive;
store them privately and delete them when no longer needed.
