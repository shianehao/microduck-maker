"""Offline checks for audit.py; the simulated bus never opens a serial port."""
import contextlib
import io
import json
import struct
import tempfile
import threading
import unittest
from pathlib import Path

import audit
import feetech
from fd_mac import DemoBus

GUIDE_MODEL = Path(__file__).resolve().parent.parent / 'servo-guide/site/model/model.json'


def healthy_regs(sid):
    r = bytearray(91)
    r[0], r[1], r[5], r[6], r[8], r[33], r[55] = 3, 46, sid, 0, 1, 4, 1
    struct.pack_into('<H', r, 3, 7946)
    struct.pack_into('<H', r, 11, 4095)
    r[19], r[14], r[15], r[21], r[22], r[23] = 13, 100, 40, 32, 40, 0
    struct.pack_into('<H', r, 56, 2048)
    r[62], r[63] = 74, 31
    return r


class FakeBus(DemoBus):
    """15 healthy joints; records every write; can ignore chosen writes."""
    def __init__(self, ids=tuple(audit.JOINTS)):
        self._io_lock = threading.RLock()
        self.stats = dict(tx=0, rx_ok=0, timeout=0, bad_checksum=0, bad_id=0)
        self.regs = {sid: healthy_regs(sid) for sid in ids}
        self.writes = []
        self.ignore = set()
        self.before_write = None

    def write(self, sid, addr, data, wait=True):
        if self.before_write:
            self.before_write(sid, addr)
        self.writes.append((sid, addr, bytes(data)[0]))
        if (sid, addr) in self.ignore:
            return 0  # FD-style success reply for a write that did not stick
        return super().write(sid, addr, data, wait)


class TTY(io.StringIO):
    def isatty(self):
        return True


class AuditTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.dir = Path(self.temp.name)
        self.bus = FakeBus()

    def run_audit(self, *args, stdin=None):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            code = audit.main(['--port', '/dev/fake', '--out', str(self.dir / 'audit.json'), *args],
                              bus_factory=lambda port: self.bus, stdin=stdin or TTY(''),
                              data_dir=self.dir / 'backup')
        return code, out.getvalue()

    def eeprom_writes(self):
        return [w for w in self.bus.writes if w[1] != audit.LOCK_ADDR]

    def test_healthy_bus_table_and_json(self):
        code, text = self.run_audit()
        self.assertEqual(code, 0, text)
        self.assertNotIn('✗', text)
        self.assertIn('全部通过', text)
        for sid, (_, joint) in audit.JOINTS.items():
            self.assertRegex(text, rf'(?m)^{sid}\s+{joint}\s+7946\s+3\.46\s+✓')
        data = json.loads((self.dir / 'audit.json').read_text())
        self.assertTrue(data['ok'])
        self.assertEqual(sorted(map(int, data['servos'])), sorted(audit.JOINTS))
        for s in data['servos'].values():
            self.assertEqual(s['port'], '/dev/fake')
            self.assertIn('time', s)
            self.assertEqual(s['dump']['format'], 'microduck-fd-v1')
            self.assertEqual(len(s['dump']['raw']), audit.HD_END)
            self.assertTrue(all(c['ok'] for c in s['checks']))
        self.assertEqual(self.bus.writes, [])

    def test_each_mismatch_flagged(self):
        for key, title, addr, size, expected, _ in audit.EXPECTED:
            with self.subTest(key=key):
                self.bus = FakeBus()
                r = self.bus.regs[22]
                r[addr + size - 1] ^= 1  # high byte for words: model 7946 / firmware 3.46 both change
                code, text = self.run_audit()
                self.assertEqual(code, 1)
                data = json.loads((self.dir / 'audit.json').read_text())
                checks = {c['key']: c for c in data['servos']['22']['checks']}
                self.assertFalse(checks[key]['ok'])
                self.assertEqual([k for k, c in checks.items() if not c['ok']], [key])
                row = next(l for l in text.splitlines() if l.startswith('22 '))
                self.assertIn('✗', row)
                for line in text.splitlines():
                    if line[:3].strip().isdigit() and not line.startswith('22 '):
                        self.assertNotIn('✗', line)

    def test_firmware_displayed_from_registers_0_and_1(self):
        self.bus.regs[10][1] = 45
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('3.45✗', text)

    def test_status_bits_decoded_and_info_fields(self):
        r = self.bus.regs[11]
        r[65] = 0b101  # voltage + overheat
        struct.pack_into('<H', r, 31, 0x8000 | 1500)
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('✗5 电压、温度', text)
        self.assertIn('-1500 偏大', text)
        info = json.loads((self.dir / 'audit.json').read_text())['servos']['11']['info']
        self.assertEqual((info['offset'], info['offset_large'], info['volt']), (-1500, True, 7.4))

    def test_offset_is_sign_magnitude_bit15(self):
        for raw, expected in ((0x8001, -1), (0x07B2, 1970), (0x0800, 2048), (0x8000, 0), (0x0001, 1)):
            with self.subTest(raw=hex(raw)):
                self.assertEqual(audit.signed_offset(raw), expected)

    def test_demo_calibrate_writes_sign_magnitude_offset(self):
        r = self.bus.regs[10]
        struct.pack_into('<H', r, 56, 2047)  # one count below centre
        self.bus._send(10, feetech.CALIBRATE)
        self.assertEqual(struct.unpack_from('<H', r, 31)[0], 0x8001)
        self.assertEqual(audit.signed_offset(struct.unpack_from('<H', r, 31)[0]), -1)

    def test_current_column_and_hint_on_status_bit3(self):
        code, text = self.run_audit()
        self.assertEqual(code, 0, text)
        self.assertIn('电流≈mA', text)
        self.assertNotIn('断开电池', text)
        r = self.bus.regs[12]
        r[69:71] = bytes([4, 0])
        code, text = self.run_audit()
        self.assertEqual(code, 0, text)
        row = next(l for l in text.splitlines() if l.startswith('12 '))
        self.assertTrue(row.endswith('26'), row)

    def test_abnormal_current_flagged_with_torque_off(self):
        r = self.bus.regs[12]
        r[69:71] = bytes([244, 7])  # 2036 raw, as seen on the real bus
        r[65] = 1 << 3
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        row = next(l for l in text.splitlines() if l.startswith('12 '))
        self.assertIn('13234', row)
        self.assertIn('电流读数异常（扭矩关闭）', row)
        self.assertIn('✗8 电流', row)
        self.assertIn('断开电池并拔下 URT-2 的 USB', text)
        info = json.loads((self.dir / 'audit.json').read_text())['servos']['12']['info']
        self.assertFalse(info['current_ok'])

    def test_abnormal_current_alone_fails_and_hints(self):
        struct.pack_into('<H', self.bus.regs[11], 69, 0x8000 | 100)  # -650 mA
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('-650', text)
        self.assertIn('电流读数异常（扭矩关闭）', text)
        self.assertIn('等 10 秒', text)

    def test_status_bit3_alone_hints_and_fails(self):
        self.bus.regs[13][65] = 1 << 3
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('先接电池再插 USB', text)

    def test_factory_id_reported_and_never_fixed(self):
        self.bus.regs[1] = healthy_regs(1)
        self.bus.regs[1][19] = 0
        self.bus.regs[40] = healthy_regs(40)
        self.bus.regs[40][14] = 0
        code, text = self.run_audit('--ids', '0-50', '--fix', stdin=TTY('yes\n'))
        self.assertEqual(code, 1)
        self.assertIn('ID 1 应答：仍是出厂 ID', text)
        self.assertIn('ID 40 应答：不是 MicroDuck 关节 ID', text)
        self.assertIn('同 ID', text)
        self.assertEqual(self.bus.writes, [])

    def test_missing_joints_listed(self):
        del self.bus.regs[13], self.bus.regs[34]
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('缺少关节 ID 13（right_knee', text)
        self.assertIn('缺少关节 ID 34（mouth', text)
        self.assertEqual(json.loads((self.dir / 'audit.json').read_text())['missing'], [13, 34])

    def test_fix_writes_only_differing_protection_registers_after_yes(self):
        r = self.bus.regs[10]
        r[19], r[15] = 0, 35
        r[21] = 0  # PID mismatch is reported, never fixed
        backups = self.dir / 'backup'

        def before_write(sid, addr):
            self.assertTrue(list(backups.glob(f'*id{sid}-*.json')), 'backup must exist before writing')
        self.bus.before_write = before_write
        code, text = self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertEqual(self.bus.writes, [(10, 55, 0), (10, 19, 13), (10, 15, 40), (10, 55, 1)])
        self.assertEqual((r[19], r[14], r[15], r[21], r[55]), (13, 100, 40, 0, 1))
        self.assertIn('19: 0 → 13，15: 35 → 40', text)
        self.assertIn('✓ 已生效', text)
        self.assertEqual(code, 1)  # P is still wrong
        backup = json.loads(next(backups.glob('*id10-*.json')).read_text())
        self.assertEqual(backup['format'], 'microduck-fd-v1')
        self.assertEqual((backup['raw'][19], backup['raw'][15]), (0, 35))
        fixed = json.loads((self.dir / 'audit.json').read_text())['servos']['10']['fixed']
        self.assertTrue(fixed['ok'])

    def test_fix_success_exits_zero(self):
        self.bus.regs[33][14] = 120
        code, text = self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertEqual(code, 0, text)
        self.assertEqual(self.eeprom_writes(), [(33, 14, 100)])

    def test_fix_requires_typed_yes(self):
        self.bus.regs[10][19] = 0
        for answer in ('', 'y\n', 'YES please\n'):
            with self.subTest(answer=answer):
                code, text = self.run_audit('--fix', stdin=TTY(answer))
                self.assertEqual(code, 1)
                self.assertIn('已取消', text)
                self.assertEqual(self.bus.writes, [])

    def test_fix_refuses_non_tty(self):
        self.bus.regs[10][19] = 0
        code, text = self.run_audit('--fix', stdin=io.StringIO('yes\n'))
        self.assertEqual(code, 2)
        self.assertIn('不是终端', text)
        self.assertEqual(self.bus.writes, [])
        self.assertFalse((self.dir / 'backup').exists() and list((self.dir / 'backup').glob('*id*')))

    def test_fix_skips_servo_with_torque_on(self):
        self.bus.regs[10][19] = 0
        self.bus.regs[10][40] = 1
        self.bus.regs[20][19] = 0
        code, text = self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertEqual(code, 1)
        self.assertIn('ID 10：扭矩开启，跳过', text)
        self.assertEqual({w[0] for w in self.bus.writes}, {20})

    def test_fix_rechecks_torque_before_writing(self):
        self.bus.regs[10][19] = 0
        bus = self.bus
        stdin = TTY('yes\n')
        real_readline = stdin.readline

        def readline():  # torque switched on after the audit read
            bus.regs[10][40] = 1
            return real_readline()
        stdin.readline = readline
        code, text = self.run_audit('--fix', stdin=stdin)
        self.assertEqual(code, 1)
        self.assertIn('ID 10：扭矩已开启，跳过', text)
        self.assertEqual(bus.writes, [])

    def test_fix_reports_ignored_write(self):
        self.bus.regs[12][19] = 0
        self.bus.regs[12][14] = 90
        self.bus.ignore.add((12, 19))
        code, text = self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertEqual(code, 1)
        self.assertIn('寄存器 19：0 → 13，回读 0 ✗ 未生效', text)
        self.assertIn('寄存器 14：90 → 100，回读 100 ✓ 已生效', text)
        self.assertIn('修改后：仍有未通过项', text)
        self.assertEqual(self.bus.regs[12][55], 1)

    def test_backup_failure_prevents_writes(self):
        self.bus.regs[10][19] = 0
        (self.dir / 'backup').write_text('not a directory')
        code, text = self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertEqual(code, 1)
        self.assertIn('备份失败', text)
        self.assertEqual(self.bus.writes, [])

    def test_write_allowlist_enforced(self):
        self.assertEqual(audit.WRITE_ALLOWLIST, {14, 15, 19, 55})
        self.assertEqual(set(audit.FIX_REGISTERS), {14, 15, 19})
        fixable = {e[2] for e in audit.EXPECTED if e[2] in audit.FIX_REGISTERS}
        self.assertEqual(fixable, set(audit.FIX_REGISTERS))
        for addr in set(range(91)) - audit.WRITE_ALLOWLIST:
            with self.subTest(addr=addr), self.assertRaises(PermissionError):
                audit.guarded_write(self.bus, 10, addr, 0)
        for sid in (0, 1, 40, 253):
            with self.subTest(sid=sid), self.assertRaises(PermissionError):
                audit.guarded_write(self.bus, sid, 19, 13)
        self.assertEqual(self.bus.writes, [])

    def test_fix_only_ever_writes_allowlisted_registers(self):
        for sid in audit.JOINTS:
            r = self.bus.regs[sid]
            r[19], r[14], r[15], r[21], r[6], r[33] = 0, 0, 0, 0, 1, 0
        self.run_audit('--fix', stdin=TTY('yes\n'))
        self.assertTrue(self.bus.writes)
        self.assertLessEqual({w[1] for w in self.bus.writes}, audit.WRITE_ALLOWLIST)
        self.assertLessEqual({w[0] for w in self.bus.writes}, set(audit.JOINTS))

    def test_joint_table_matches_servo_guide(self):
        model = json.loads(GUIDE_MODEL.read_text())
        guide = {i['id']: (i['label'], i['joint']) for i in model['instances'] if i.get('id') is not None}
        self.assertEqual(guide, audit.JOINTS)

    def test_ids_parsing_and_usage_errors(self):
        self.assertEqual(audit.parse_ids('10,11,20-22'), [10, 11, 20, 21, 22])
        self.assertEqual(len(audit.parse_ids('0-253')), 254)
        self.assertEqual(audit.DEFAULT_IDS, sorted(audit.JOINTS) + [1])
        for bad in ('0-254', '5-3', 'x', ','):
            with self.subTest(bad=bad):
                code, text = self.run_audit('--ids', bad)
                self.assertEqual(code, 2)

    def test_bus_open_failure_exits_2(self):
        def boom(port):
            raise OSError('no such port')
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(audit.main(['--port', '/dev/none'], bus_factory=boom), 2)

    def test_read_failure_reported(self):
        original = self.bus.read

        def read(sid, addr, n):
            if sid == 14 and addr >= 40:
                raise feetech.BusError('timeout')
            return original(sid, addr, n)
        self.bus.read = read
        code, text = self.run_audit()
        self.assertEqual(code, 1)
        self.assertIn('读取失败', text)

    def test_ctrl_c_exits_130_quietly(self):
        def interrupt(sid):
            raise KeyboardInterrupt
        self.bus.ping = interrupt
        code, text = self.run_audit()
        self.assertEqual(code, 130)
        self.assertNotIn('Traceback', text)

    def test_default_backup_dir(self):
        self.assertTrue(str(audit.default_data_dir()).endswith('MicroDuck FD'))


if __name__ == '__main__':
    unittest.main()
