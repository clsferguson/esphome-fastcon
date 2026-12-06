import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1] / 'tools' / 'key_sweep.py'
FACTORY = bytes.fromhex('5e367bc4')
KEY = b'1234'


def frame(key, seq, data, kind=5, safe=None):
    header = [0x80 | (kind << 4) if kind == 5 else kind << 4, seq,
              key[3] if safe is None else safe, 0]
    data = bytes(data).ljust(12, b'\0')
    header[3] = (sum(header) + sum(data)) & 255
    body = bytes(x ^ FACTORY[i] for i, x in enumerate(header)) + bytes(
        x ^ key[i % 4] for i, x in enumerate(data))
    # Whitening is XOR; generate its stream independently bit-by-bit via the
    # protocol's seven-cell recurrence.
    ctx = [1, 1, 0, 0, 1, 0, 1]
    result = []
    for byte in bytes(15) + bytes.fromhex('8ef0aac34383') + body + bytes(2):
        a,b,c,d,e,f,g = ctx
        u, v, w = f ^ c, e ^ b, g ^ d
        stream = ((u ^ g) << 7) | ((w ^ a) << 6) | (v << 5) | (u << 4) | (w << 3) | (e << 2) | (f << 1) | g
        result.append(byte ^ stream)
        ctx = [u ^ g, w ^ a, v, u, u ^ d, (w ^ a) ^ e, v ^ f]
    return bytes(result[15:])


def run(tmp_path, frames, *options):
    capture = tmp_path / 'capture.txt'
    capture.write_text('\n'.join('f0 ff ' + f.hex(' ') for f in frames) + '\n')
    return subprocess.run([sys.executable, str(TOOL), *options, str(capture)], text=True, capture_output=True)


class KeySweepTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.tmp_path = Path(self.temp.name)

    def test_recover_independent_controls(self):
        tmp_path = self.tmp_path
        result = run(tmp_path, [frame(KEY, 1, [0x22, 1, 0x80]), frame(KEY, 2, [0x72, 2, 0xff, 9, 8, 7])])
        assert result.returncode == 0, result.stderr + result.stdout
        assert result.stdout.strip() == KEY.hex().upper()


    def test_single_frame_rejected(self):
        tmp_path = self.tmp_path
        result = run(tmp_path, [frame(KEY, 1, [0x22, 1, 0x80])])
        assert result.returncode != 0
        assert 'independent' in (result.stdout + result.stderr).lower()


    def test_duplicate_frames_rejected(self):
        tmp_path = self.tmp_path
        f = frame(KEY, 1, [0x22, 1, 0x80])
        result = run(tmp_path, [f, f])
        assert result.returncode != 0
        assert 'independent' in (result.stdout + result.stderr).lower()


    def test_heartbeat_safe_key_is_light_id(self):
        tmp_path = self.tmp_path
        result = run(tmp_path, [frame(KEY, 1, [0x22, 1, 0x80]), frame(KEY, 2, [0x34, 2, 0xff], kind=3, safe=2)])
        assert result.returncode == 0, result.stderr + result.stdout
        assert result.stdout.strip() == KEY.hex().upper()


    def test_unwrapped_status_and_unverified_control_safe_byte(self):
        tmp_path = self.tmp_path
        control = frame(KEY, 1, [0x22, 1, 0x80], safe=2)
        status = frame(KEY, 2, [0x34, 2, 0xff], kind=3, safe=2)
        # Invert whitening using the test encoder's stream, then keep only body.
        # The second stream invocation is symmetric for the payload.
        ctx = [1, 1, 0, 0, 1, 0, 1]
        out = []
        for byte in bytes(15) + status:
            a,b,c,d,e,f,g = ctx
            u,v,w = f ^ c,e ^ b,g ^ d
            out.append(byte ^ (((u ^ g) << 7) | ((w ^ a) << 6) | (v << 5) | (u << 4) | (w << 3) | (e << 2) | (f << 1) | g))
            ctx = [u ^ g,w ^ a,v,u,u ^ d,(w ^ a) ^ e,v ^ f]
        result = run(tmp_path, [control, bytes(out[21:37])])
        assert result.returncode == 0, result.stderr + result.stdout
        assert result.stdout.strip() == KEY.hex().upper()


    def test_explicit_controller_prefilter(self):
        tmp_path = self.tmp_path
        frames = [frame(KEY, 1, [0x22, 1, 0x80]), frame(KEY, 2, [0x34, 2, 0xff], kind=3, safe=2)]
        result = run(tmp_path, frames, '--controller-controls')
        assert result.returncode == 0, result.stderr + result.stdout
        assert result.stdout.strip() == KEY.hex().upper()
        bad_control = frame(KEY, 1, [0x22, 1, 0x80], safe=2)
        result = run(tmp_path, [bad_control, frames[1]], '--controller-controls')
        assert result.returncode != 0


    def test_collision_is_not_silent(self):
        tmp_path = self.tmp_path
        # Both different payloads checksum-close under 1234 and 2224.
        payloads = [[158, 148, 190, 44, 172, 198, 127, 91, 126, 242, 143, 45],
                    [185, 148, 49, 224, 106, 217, 106, 58, 30, 31, 28, 86]]
        frames = [frame(KEY, n + 1, p) for n, p in enumerate(payloads)]
        result = run(tmp_path, frames)
        assert result.returncode != 0
        assert 'ambiguous' in result.stderr.lower()
        assert KEY.hex().upper() in result.stdout.splitlines()
        assert b'2224'.hex().upper() in result.stdout.splitlines()
        # Type-3 status has structure that distinguishes these candidates.
        result = run(tmp_path, frames + [frame(KEY, 3, [0x34, 2, 0xff], kind=3, safe=2)])
        assert result.returncode == 0, result.stderr + result.stdout
        assert result.stdout.strip() == KEY.hex().upper()
