"""Protocol, geometry and process-lifecycle tests; no GPU required.
Run: python -m unittest discover -s tests -p live_splat_test.py -v
"""
import asyncio
import json
import math
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from live_splat import LiveSplats, anchors_moved, pack_splats, seed_unseen, validate_update


def fixture(path, x=0):
    names = ['x', 'y', 'z', 'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3', 'f_dc_0', 'f_dc_1', 'f_dc_2', 'opacity']
    h = 'ply\nformat binary_little_endian 1.0\nelement vertex 1\n' + ''.join('property float '+n+'\n' for n in names) + 'end_header\n'
    Path(path).write_bytes(h.encode()+struct.pack('<14f', x, 0, .1, *([math.log(.02)]*3), 1, 0, 0, 0, 0, 0, 0, 0))


def update():
    return {'transforms': {'w': 480, 'h': 300, 'fl_x': 471., 'fl_y': 471., 'cx': 240., 'cy': 150.,
                          'frames': [{'file_path': f'images/{i:05}.jpg', 'transform_matrix': [[1,0,0,i*.1],[0,1,0,0],[0,0,1,0],[0,0,0,1]]} for i in range(1,4)]},
            'measured': [0.,0.,.1,128,128,128], 'floor': [], 'anchors': [[0.,0.,0.]]}


class GeometryTests(unittest.TestCase):
    def test_reject_paths_nonfinite_and_duplicate_frames(self):
        for field, value in [('file_path', '../outside.jpg'), ('transform_matrix', [[math.nan]*4]*4)]:
            u = update(); u['transforms']['frames'][0][field] = value
            with self.assertRaises(ValueError): validate_update(u)
        u = update(); u['transforms']['frames'][1] = u['transforms']['frames'][0]
        with self.assertRaises(ValueError): validate_update(u)
        u = update(); u['measured'][0] = math.inf
        with self.assertRaises(ValueError): validate_update(u)
        u = update(); u['transforms']['frames'][0] = None
        with self.assertRaises(ValueError): validate_update(u)

    def test_preserve_frame_and_quaternion(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/'model.ply'; fixture(p, 2)
            b, n = pack_splats(p)
            self.assertEqual((len(b), n), (32, 1))
            xyz = struct.unpack_from('<3f', b)
            self.assertAlmostEqual(xyz[0], 2); self.assertAlmostEqual(xyz[2], .1)
            self.assertEqual(b[24:], bytes([128,128,128,128,255,128,128,128]))

    def test_unseen_seeds_and_cap(self):
        with tempfile.TemporaryDirectory() as tmp:
            a, b = Path(tmp)/'a.ply', Path(tmp)/'b.ply'; fixture(a)
            self.assertEqual(seed_unseen(a, b, [0,0,.1,255,0,0], 1000), 0)
            self.assertEqual(seed_unseen(a, b, [2,0,.2,255,0,0], 1000), 1)
            self.assertEqual(pack_splats(b)[1], 2)
            seed_unseen(a, b, [2,0,.2,255,0,0], 1)
            self.assertEqual(pack_splats(b)[1], 1)

    def test_loop_closure_and_angle_wrap(self):
        self.assertTrue(anchors_moved([[0,0,0]], [[.1,0,0]]))
        self.assertTrue(anchors_moved([[0,0,0]], [None]))
        self.assertFalse(anchors_moved([[0,0,math.pi-.001]], [[0,0,-math.pi+.001]]))


class LifecycleTests(unittest.IsolatedAsyncioTestCase):
    async def test_batches_resume_new_regions_and_loop_closure(self):
        with tempfile.TemporaryDirectory() as tmp:
            service = LiveSplats(tmp, sys.executable, steps=2000)
            commands = []
            async def launch(*args, **kwargs):
                commands.append(args)
                output = Path(args[args.index('--export-path')+1]); output.mkdir(exist_ok=True)
                fixture(output/args[args.index('--export-name')+1])
                class Process:
                    returncode = None
                    async def wait(self): self.returncode = 0; return 0
                    def kill(self): self.returncode = -9
                return Process()
            with patch('live_splat.asyncio.create_subprocess_exec', side_effect=launch):
                session = (await service.new_session())['session']
                for i in range(1,4):
                    await service.request('POST', [session,'image',f'{i:05}.jpg'], b'\xff\xd8payload\xff\xd9')
                self.assertEqual((service.directory/'images/00001.jpg').stat().st_size,16387)
                u = update(); await service.request('POST',[session,'update'],json.dumps(u).encode())
                await service.task
                self.assertEqual(service.version,2)
                self.assertEqual(service.total,4000)
                self.assertEqual(commands[-1][commands[-1].index('--start-iter')+1], '2000')
                # A later update must resume the checkpoint even after the task went idle.
                u['measured'] += [2,0,.1,255,0,0]
                await service.request('POST',[session,'update'],json.dumps(u).encode()); await service.task
                self.assertEqual(service.total,6000)
                self.assertEqual(commands[-1][commands[-1].index('--start-iter')+1], '4000')
                await service.request('POST',[session,'pause'],b'{}')
                self.assertEqual((await service.request('POST',[session,'update'],json.dumps(u).encode()))[0],409)
                await service.request('POST',[session,'resume'],b'{}')
                # A loop closure invalidates the display immediately and restarts geometry.
                u['anchors'][0][0] = .2
                await service.request('POST',[session,'update'],json.dumps(u).encode())
                self.assertIsNone(service.model); self.assertEqual(service.epoch,1)
                await service.task
                self.assertEqual(service.total,4000)
                self.assertEqual(commands[-2][commands[-2].index('--start-iter')+1], '0')
                await service.close()

    async def test_session_reset_cancels_brush_and_rejects_old_uploads(self):
        with tempfile.TemporaryDirectory() as tmp:
            s = LiveSplats(tmp, sys.executable)
            old = (await s.new_session())['session']
            process = None
            async def launch(*args, **kwargs):
                nonlocal process
                class Process:
                    returncode = None
                    async def wait(self):
                        while self.returncode is None: await asyncio.sleep(.01)
                        return self.returncode
                    def kill(self): self.returncode = -9
                process = Process(); return process
            with patch('live_splat.asyncio.create_subprocess_exec', side_effect=launch):
                for i in range(1,4): await s.request('POST',[old,'image',f'{i:05}.jpg'],b'\xff\xd8x\xff\xd9')
                await s.request('POST',[old,'update'],json.dumps(update()).encode())
                while process is None: await asyncio.sleep(.01)
                new = (await s.new_session())['session']
                self.assertNotEqual(old,new); self.assertEqual(process.returncode,-9)
                self.assertEqual((await s.request('POST',[old,'update'],b'{}'))[0],409)
                self.assertIsNone(s.model)
                await s.close()


if __name__ == '__main__': unittest.main()
