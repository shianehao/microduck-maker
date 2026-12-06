#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""整机 15 颗 HD-1910 的 EEPROM 体检；--fix 只修三项保护参数。

默认只读：ping → 读内存表 → 对照 EXPECTED → 打印表格并保存 JSON。
--fix 只写 19/14/15（WRITE_ALLOWLIST），写前备份、终端输入 yes，写后回读为准。
协议全部走 feetech.FeetechBus；HD 内存表与演示设备沿用 fd_mac。
另有只读的「一致性比对」：配置区 EEPROM 在舵机之间互相比较，差异只警告；--compare 可离线读已有 JSON。
"""
import argparse
import json
import os
import sys
import time
import unicodedata
from pathlib import Path

import feetech
from fd_mac import HD_REGISTERS, DemoBus

# MicroDuck 关节 ID ↔ 名称。与 tools/servo-guide（site/model/model.json）一致，测试会核对。
JOINTS = {
    10: ('右髋偏航', 'right_hip_yaw'), 11: ('右髋侧摆', 'right_hip_roll'),
    12: ('右髋俯仰', 'right_hip_pitch'), 13: ('右膝', 'right_knee'), 14: ('右踝', 'right_ankle'),
    20: ('左髋偏航', 'left_hip_yaw'), 21: ('左髋侧摆', 'left_hip_roll'),
    22: ('左髋俯仰', 'left_hip_pitch'), 23: ('左膝', 'left_knee'), 24: ('左踝', 'left_ankle'),
    30: ('颈部俯仰', 'neck_pitch'), 31: ('头部俯仰', 'head_pitch'), 32: ('头部左右转', 'head_yaw'),
    33: ('头部侧倾', 'head_roll'), 34: ('嘴', 'mouth'),
}
FACTORY_ID = 1
DEFAULT_IDS = sorted(JOINTS) + [FACTORY_ID]

# ---- 期望值：MicroDuck HD-1910 出厂调试标准 ----
# (键, 表头, 地址, 字节数, 期望值, 说明)。值按小端读取；固件为 0/1 两字节，显示成「主.次」。
EXPECTED = (
    ('model', '型号', 3, 2, 7946, '3/4 小端，与 servo-debug 显示一致'),
    ('firmware', '固件', 0, 2, 3 + 46 * 256, '0 主版本 . 1 次版本 = 3.46'),
    ('baud', '波特率', 6, 1, 0, '0 = 1 Mbps'),
    ('response', '应答', 8, 1, 1, '应答状态级别'),
    ('mode', '模式', 33, 1, 4, '运行模式'),
    ('unload', '卸载', 19, 1, 13, '卸载条件：电压 + 过热 + 过流'),
    ('max_volt', '最高V', 14, 1, 100, '最高输入电压 10.0 V（0.1 V）'),
    ('min_volt', '最低V', 15, 1, 40, '最低输入电压 4.0 V（0.1 V）'),
    ('p', 'P', 21, 1, 32, '位置环 P'),
    ('d', 'D', 22, 1, 40, '位置环 D'),
    ('i', 'I', 23, 1, 0, '位置环 I'),
    ('torque', '扭矩', 40, 1, 0, '体检时总线应处于断扭静止状态'),
    ('status', '状态', 65, 1, 0, '舵机状态位，非 0 表示保护触发'),
)
LARGE_OFFSET = 1024           # |位置偏移| 超过此值只提示，装机后会重新校零
CURRENT_MA_PER_LSB = 6.5      # 当前电流寄存器 69–70，约 6.5 mA/LSB（近似值）
CURRENT_LIMIT_MA = 500        # 扭矩关闭时 |电流| 超过此值判为异常（正常静止约 26–33 mA）
FIX_REGISTERS = (19, 14, 15)  # --fix 唯一允许修改的寄存器
LOCK_ADDR = 55
WRITE_ALLOWLIST = frozenset(FIX_REGISTERS) | {LOCK_ADDR}
HD_END = 87                   # 与 fd_mac.snapshot 相同，HD 内存表只读到 86

# ---- 一致性比对：没有已知「正确值」的 EEPROM 寄存器，改为舵机之间互相比较（只读，只警告） ----
CONSISTENCY_MIN_SERVOS = 3    # 少于 3 颗应答的舵机没有「多数」可言，跳过比对
CONSISTENCY_END = 40          # 配置区 0–39；40 起为 SRAM / 反馈 / 出厂区
# 比对单元 = HD_REGISTERS 里已知宽度的寄存器按整值比；表里没有的地址（如 29）逐字节比。
# 不参与比对的地址及理由：
CONSISTENCY_EXCLUDED = {
    0: '只读：固件版本（已由 EXPECTED 检查）', 1: '只读：固件版本（已由 EXPECTED 检查）',
    2: '只读：END 字节序', 3: '只读：型号（已由 EXPECTED 检查）', 4: '只读：型号（已由 EXPECTED 检查）',
    5: '每颗舵机的 ID 本来就不同', 7: '次级 ID（表里标「预留/应答延时」），可以每颗不同',
    9: '最小角度限制：各关节机械行程不同，本工具只显示不判定',
    11: '最大角度限制：各关节机械行程不同，本工具只显示不判定',
    31: '位置偏移（31–32）：每颗舵机装配后各自校零',
}
# 寄存器含义在来源之间说法不一（见 README）；名称沿用 feetech.REGISTERS，输出时加注
CONSISTENCY_DISPUTED = frozenset({34, 35, 36})


def consistency_units():
    """配置区内参与比对的 [(起始地址, 字节数)]。"""
    units, addr = [], 0
    while addr < CONSISTENCY_END:
        size = HD_REGISTERS[addr][1] if addr in HD_REGISTERS else 1
        if addr not in CONSISTENCY_EXCLUDED:
            units.append((addr, size))
        addr += size
    return units


def compare_consistency(raws):
    """raws: {舵机 ID: 内存表字节}。返回可直接写进 JSON 的比对结果（不含任何总线访问）。"""
    ids = sorted(raws)
    result = dict(servos=ids, min_servos=CONSISTENCY_MIN_SERVOS, skipped=len(ids) < CONSISTENCY_MIN_SERVOS,
                  compared=[a for a, _ in consistency_units()],
                  excluded={str(a): why for a, why in sorted(CONSISTENCY_EXCLUDED.items())},
                  differences=[])
    if result['skipped']:
        return result
    for addr, size in consistency_units():
        by_value = {}
        for sid in ids:
            by_value.setdefault(word(raws[sid], addr, size), []).append(sid)
        if len(by_value) == 1:
            continue
        ranked = sorted(by_value.items(), key=lambda kv: (-len(kv[1]), kv[0]))
        tie = len(ranked[0][1]) == len(ranked[1][1])
        majority = None if tie else ranked[0][0]
        result['differences'].append(dict(
            addr=addr, size=size, name=HD_REGISTERS[addr][0] if addr in HD_REGISTERS else '',
            disputed=addr in CONSISTENCY_DISPUTED, majority=majority, tie=tie,
            majority_count=len(ranked[0][1]),
            values=[dict(value=v, ids=who) for v, who in ranked],
            outliers=[dict(id=sid, value=v) for v, who in ranked if v != majority for sid in who]
            if not tie else []))
    return result


def format_consistency(result):
    lines = ['一致性比对（各舵机互相比较配置区 EEPROM；差异只是警告，不影响结论和退出码）：']
    n = len(result['servos'])
    if result['skipped']:
        lines.append(f'  已跳过：只有 {n} 颗舵机应答，至少需要 {result["min_servos"]} 颗才能取多数。')
        return lines
    if not result['differences']:
        lines.append(f'  {n} 颗舵机的 {len(result["compared"])} 个比对项全部一致。')
        return lines
    for d in result['differences']:
        name = f' {d["name"]}' if d['name'] else ''
        note = '（含义说法不一）' if d['disputed'] else ''
        head = f'  地址 {d["addr"]}{name}{note}：'
        if d['tie']:
            lines.append(head + '无多数；' + '，'.join(
                f'{v["value"]} × {len(v["ids"])}（ID {",".join(map(str, v["ids"]))}）' for v in d['values']))
        else:
            lines.append(head + f'多数 {d["majority"]}（{d["majority_count"]}/{n} 颗）；与多数不同：' +
                         '，'.join(f'ID {o["id"]}={o["value"]}' for o in d['outliers']))
    return lines


POWER_CYCLE_HINT = ('提示：断开电池并拔下 URT-2 的 USB（信号线会给舵机倒灌供电，只拔电池不会真正断电），'
                    '等 10 秒，先接电池再插 USB，然后重新体检。')

EXIT_OK, EXIT_FAIL, EXIT_USAGE, EXIT_INTERRUPT = 0, 1, 2, 130


def default_data_dir():
    """备份目录：macOS 与 servo-debug 相同；其他系统用 XDG 数据目录。"""
    if sys.platform == 'darwin':
        return Path.home() / 'Library/Application Support/MicroDuck FD'
    base = os.environ.get('XDG_DATA_HOME') or Path.home() / '.local/share'
    return Path(base) / 'MicroDuck FD'


def parse_ids(text):
    ids = set()
    for part in text.split(','):
        part = part.strip()
        if not part:
            continue
        lo, _, hi = part.partition('-')
        lo, hi = int(lo), int(hi or lo)
        if not 0 <= lo <= hi <= 253:
            raise ValueError(f'ID 范围须在 0–253 之间：{part}')
        ids.update(range(lo, hi + 1))
    if not ids:
        raise ValueError('ID 列表为空')
    return sorted(ids)


def word(raw, addr, size):
    return int.from_bytes(bytes(raw[addr:addr + size]), 'little')


def signed_offset(v):
    """位置偏移（寄存器 31–32，小端）：HD-1910 为 BIT15 符号位的符号加幅值。

    实测（固件 3.46，型号 7946，2026-12-05）：把偏移设为约 -1 的舵机读出字节 [1, 128]
    = 0x8001；FD「Offset」按钮后另一颗读出 1970（0x07B2，即 4018 - 2048，为正）。
    Feetech STS 文档写 BIT11，但本舵机用 BIT15，所以 ≥ 2048 的正偏移不能当负数。
    """
    return -(v & 0x7FFF) if v & 0x8000 else v


def current_ma(raw):
    """当前电流（寄存器 69–70）：BIT15 符号位，约 6.5 mA/LSB。"""
    return feetech.sign15(word(raw, 69, 2)) * CURRENT_MA_PER_LSB


def snapshot(bus, sid):
    """读 0–86，格式同 fd_mac 的 microduck-fd-v1，可在网页「载入 JSON 对照」。

    不因应答里的状态字节拒绝读取：保护触发的舵机正是要体检的对象。
    """
    raw, errs = bytearray(), set()
    for start in range(0, HD_END, 10):
        n = min(10, HD_END - start)
        for attempt in range(4):
            try:
                err, data = bus.read(sid, start, n)
                break
            except feetech.BusError as exc:
                if attempt == 3:
                    raise feetech.BusError(f'地址 {start}: {exc}')
                time.sleep(0.01)
        raw += data
        if err:
            errs.add(err)
    rows = [dict(addr=addr, name=name, size=size, area=area, value=word(raw, addr, size))
            for addr, (name, size, area) in sorted(HD_REGISTERS.items()) if addr + size <= HD_END]
    return dict(format='microduck-fd-v1', id=sid, time=time.time(),
                demo=isinstance(bus, DemoBus), rows=rows, raw=list(raw), reply_status=sorted(errs))


def evaluate(raw):
    checks = []
    for key, title, addr, size, expected, note in EXPECTED:
        value = word(raw, addr, size)
        checks.append(dict(key=key, title=title, addr=addr, value=value,
                           expected=expected, ok=value == expected, note=note))
    offset = signed_offset(word(raw, 31, 2))
    ma = current_ma(raw)
    info = dict(
        current_ma=ma, current_ok=raw[40] != 0 or abs(ma) <= CURRENT_LIMIT_MA,
        status_current=bool(raw[65] >> 3 & 1),
        angle_min=word(raw, 9, 2), angle_max=word(raw, 11, 2),
        offset=offset, offset_large=abs(offset) > LARGE_OFFSET,
        volt=raw[62] / 10, temp=raw[63],
        status_text='、'.join(n for b, n in feetech.STATUS_BITS.items() if raw[65] >> b & 1),
    )
    return checks, info


def show(check):
    v = check['value']
    if check['key'] == 'firmware':
        v = f'{v & 0xFF}.{v >> 8}'
    return '✓' if check['ok'] else f'✗{v}'


def width(s):
    return sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in s)


def table(rows):
    widths = [max(width(r[i]) for r in rows) for i in range(len(rows[0]))]
    return '\n'.join('  '.join(c + ' ' * (w - width(c)) for c, w in zip(r, widths)).rstrip()
                     for r in rows)


class Audit:
    def __init__(self, bus, port, out=print):
        self.bus, self.port, self.out = bus, port, out
        self.servos = {}

    def run(self, ids):
        found = [sid for sid in ids if self.bus.ping(sid) is not None]
        for sid in found:
            entry = dict(id=sid, port=self.port, time=time.time(),
                         label=JOINTS.get(sid, ('', ''))[0], joint=JOINTS.get(sid, ('', ''))[1])
            try:
                entry['dump'] = snapshot(self.bus, sid)
                entry['checks'], entry['info'] = evaluate(entry['dump']['raw'])
            except feetech.BusError as exc:
                entry['error'] = str(exc)
            self.servos[sid] = entry
        self.scanned = list(ids)
        self.missing = [sid for sid in JOINTS if sid in ids and sid not in self.servos]
        self.unexpected = [sid for sid in self.servos if sid not in JOINTS]

    def ok(self):
        return (not self.missing and not self.unexpected and
                all('error' not in s and all(c['ok'] for c in s['checks']) and s['info']['current_ok']
                    for s in self.servos.values()))

    def report(self):
        heads = ['ID', '关节', *[t for _, t, *_ in EXPECTED], '角度限制', '偏移', '电压', '温度', '电流≈mA']
        rows = [heads]
        for sid, s in sorted(self.servos.items()):
            if 'error' in s:
                rows.append([str(sid), s['joint'] or '—', f'读取失败：{s["error"]}'] + [''] * (len(heads) - 3))
                continue
            i = s['info']
            cells = [show(c) for c in s['checks']]
            # 型号和固件直接显示数值，方便核对
            cells[0] = f"{s['checks'][0]['value']}{'' if s['checks'][0]['ok'] else '✗'}"
            fw = s['checks'][1]
            cells[1] = f"{fw['value'] & 0xFF}.{fw['value'] >> 8}{'' if fw['ok'] else '✗'}"
            status = s['checks'][-1]
            if not status['ok']:
                cells[-1] = f"✗{status['value']} {i['status_text']}"
            rows.append([str(sid), s['joint'] or ('（出厂 ID）' if sid == FACTORY_ID else '（非关节）'), *cells,
                         f"{i['angle_min']}–{i['angle_max']}",
                         f"{i['offset']}{' 偏大' if i['offset_large'] else ''}",
                         f"{i['volt']:.1f}V", f"{i['temp']}°C",
                         f"{i['current_ma']:.0f}" + ('' if i['current_ok'] else ' ✗电流读数异常（扭矩关闭）')])
        if len(rows) > 1:
            self.out(table(rows))
        else:
            self.out('扫描范围内没有舵机应答。')
        self.out('期望：' + '，'.join(
            f"{t}={'3.46' if k == 'firmware' else e}" for k, t, a, n, e, _ in EXPECTED))
        if any(s.get('info', {}).get('offset_large') for s in self.servos.values()):
            self.out(f'提示：位置偏移绝对值超过 {LARGE_OFFSET}，仅供参考；装机后会重新校零。')
        if any(s.get('info', {}).get('status_current') or not s.get('info', {}).get('current_ok', True)
               for s in self.servos.values()):
            self.out(POWER_CYCLE_HINT)
        for sid in self.missing:
            self.out(f'缺少关节 ID {sid}（{JOINTS[sid][1]}，{JOINTS[sid][0]}）：未应答。')
        for sid in self.unexpected:
            if sid == FACTORY_ID:
                self.out(f'ID {sid} 应答：仍是出厂 ID，尚未分配关节编号。')
            else:
                self.out(f'ID {sid} 应答：不是 MicroDuck 关节 ID。')
        self.out('注意：两颗舵机同 ID 时应答会冲突，扫描无法可靠发现；数量对不上请逐颗单独连接核对。')
        for line in format_consistency(self.consistency()):
            self.out(line)
        self.out('结论：全部通过。' if self.ok() else '结论：存在未通过项。')

    def consistency(self):
        """只用已读到完整内存表的舵机；读取失败的不参与。"""
        return compare_consistency({sid: s['dump']['raw'] for sid, s in self.servos.items() if 'dump' in s})

    def to_json(self):
        return dict(format='microduck-audit-v1', time=time.time(), port=self.port,
                    scanned=self.scanned, ok=self.ok(), missing=self.missing, unexpected=self.unexpected,
                    servos={str(sid): s for sid, s in sorted(self.servos.items())},
                    consistency=self.consistency())


def compare_file(path, out):
    """--compare：读已有体检 JSON，只打印一致性比对，不打开串口。返回退出码。"""
    try:
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        servos = data['servos']
        if not isinstance(servos, dict):
            raise TypeError
    except (OSError, ValueError, KeyError, TypeError) as exc:
        out(f'无法读取体检 JSON {path}：{exc.__class__.__name__}（需要 audit.py 保存的 microduck-audit-v1 文件）')
        return EXIT_USAGE
    raws = {}
    for key, s in servos.items():
        raw = s.get('dump', {}).get('raw') if isinstance(s, dict) else None
        if isinstance(raw, list) and len(raw) >= CONSISTENCY_END and all(
                isinstance(b, int) and 0 <= b <= 255 for b in raw):
            raws[int(key)] = raw
    if not raws:
        out(f'{path} 里没有舵机的原始内存表字节（servos[*].dump.raw），无法比对；请重新体检生成。')
        return EXIT_USAGE
    out(f'读取 {path}：{len(raws)} 颗舵机有内存表数据。')
    for line in format_consistency(compare_consistency(raws)):
        out(line)
    return EXIT_OK


# ---- --fix ----
def guarded_write(bus, sid, addr, value):
    """所有写入都必须经过这里：只允许关节 ID、只允许 WRITE_ALLOWLIST。"""
    if sid not in JOINTS:
        raise PermissionError(f'拒绝写入非关节 ID {sid}')
    if addr not in WRITE_ALLOWLIST:
        raise PermissionError(f'拒绝写入寄存器 {addr}')
    return bus.write_u8(sid, addr, value)


def plan_fix(audit):
    """返回 (计划 {id: [(addr, 旧, 新)]}, 跳过说明)。"""
    expected = {a: e for _, _, a, n, e, _ in EXPECTED if a in FIX_REGISTERS}
    plan, skipped = {}, []
    for sid, s in sorted(audit.servos.items()):
        if sid not in JOINTS:
            continue
        if 'error' in s:
            skipped.append(f'ID {sid}：读取失败，不修改')
            continue
        raw = s['dump']['raw']
        changes = [(a, raw[a], expected[a]) for a in FIX_REGISTERS if raw[a] != expected[a]]
        if not changes:
            continue
        if word(raw, 3, 2) != 7946:
            skipped.append(f'ID {sid}：型号不是 7946，不修改')
        elif raw[40] != 0:
            skipped.append(f'ID {sid}：扭矩开启，跳过；请托住关节、关闭扭矩后再运行')
        else:
            plan[sid] = changes
    return plan, skipped


def apply_fix(bus, sid, changes, data_dir, out):
    """写一颗舵机；返回 (全部生效, 回读 {addr: 值})。"""
    def read(addr):
        err, data = bus.read(sid, addr, 1)
        return data[0]

    if read(40) != 0:
        out(f'ID {sid}：扭矩已开启，跳过。')
        return False, {}
    try:
        backup = snapshot(bus, sid)
        data_dir.mkdir(parents=True, exist_ok=True)
        path = data_dir / f"{'demo-' if backup['demo'] else ''}id{sid}-{time.time_ns()}.json"
        path.write_text(json.dumps(backup, ensure_ascii=False, indent=2))
    except (OSError, feetech.BusError) as exc:
        out(f'ID {sid}：备份失败（{exc}），不写入。')
        return False, {}
    out(f'ID {sid}：已备份到 {path}')
    readback = {}
    try:
        guarded_write(bus, sid, LOCK_ADDR, 0)
        if read(LOCK_ADDR) != 0:
            out(f'ID {sid}：EEPROM 解锁未生效，不写入。')
            return False, {}
        for addr, _, new in changes:
            guarded_write(bus, sid, addr, new)
    finally:
        guarded_write(bus, sid, LOCK_ADDR, 1)
        locked = read(LOCK_ADDR) == 1
    # FD 类工具对被忽略的写入也会回成功；以回读为准。
    stuck = locked
    for addr, old, new in changes:
        readback[addr] = read(addr)
        good = readback[addr] == new
        stuck &= good
        out(f'  寄存器 {addr}：{old} → {new}，回读 {readback[addr]} {"✓ 已生效" if good else "✗ 未生效"}')
    if not locked:
        out(f'ID {sid}：✗ EEPROM 重新上锁未通过回读，请检查连接。')
    return stuck, readback


def fix(audit, data_dir, stdin, out):
    plan, skipped = plan_fix(audit)
    for line in skipped:
        out(line)
    if not plan:
        out('--fix：没有需要修改的保护参数。')
        return not skipped
    out('\n修改计划（只写 19 卸载条件 / 14 最高电压 / 15 最低电压，写前自动备份）：')
    for sid, changes in plan.items():
        out(f'  ID {sid} {JOINTS[sid][1]}：' + '，'.join(f'{a}: {o} → {n}' for a, o, n in changes))
    if not stdin.isatty():
        out('拒绝：确认需要在终端输入 yes，标准输入不是终端。未写入任何参数。')
        return None
    out('确认总线上没有机器人主板、所有关节已托住。输入 yes 开始写入：', end='')
    if stdin.readline().strip() != 'yes':
        out('已取消，未写入任何参数。')
        return False
    ok = not skipped
    for sid, changes in plan.items():
        try:
            stuck, readback = apply_fix(audit.bus, sid, changes, data_dir, out)
        except feetech.BusError as exc:
            out(f'ID {sid}：✗ 通信失败（{exc}），请重新运行体检核对。')
            stuck, readback = False, {}
        ok &= stuck
        s = audit.servos[sid]
        for addr, value in readback.items():
            s['dump']['raw'][addr] = value
        s['checks'], s['info'] = evaluate(s['dump']['raw'])
        s['fixed'] = dict(changes=[dict(addr=a, old=o, new=n, readback=readback.get(a))
                                   for a, o, n in changes], ok=stuck)
    return ok


def open_bus(port):
    return DemoBus() if port == 'DEMO' else feetech.FeetechBus(port)


def main(argv=None, *, bus_factory=open_bus, stdin=None, data_dir=None):
    stdin = stdin or sys.stdin

    def out(*args, end='\n'):
        print(*args, end=end, flush=True)

    ap = argparse.ArgumentParser(description='MicroDuck HD-1910 整机参数体检（默认只读）')
    ap.add_argument('--port', help='串口，如 /dev/ttyUSB0；DEMO 为演示设备（除 --compare 外必填）')
    ap.add_argument('--compare', metavar='JSON', help='离线一致性比对：读已有体检 JSON，只打印比对，不打开串口')
    ap.add_argument('--ids', help='扫描范围，如 0-253 或 10,11,20-24；默认 15 个关节 ID 和出厂 ID 1')
    ap.add_argument('--out', help='体检 JSON 路径；默认保存到备份目录')
    ap.add_argument('--fix', action='store_true', help='修正 19/14/15 三项保护参数（需输入 yes）')
    try:
        a = ap.parse_args(argv)
        ids = parse_ids(a.ids) if a.ids else DEFAULT_IDS
        if a.compare and (a.port or a.fix or a.out):
            raise ValueError('--compare 是离线模式，不能与 --port / --fix / --out 同用')
        if not a.compare and not a.port:
            raise ValueError('需要 --port（或用 --compare 读取已有体检 JSON）')
    except ValueError as exc:
        out(f'参数错误：{exc}')
        return EXIT_USAGE
    except SystemExit as exc:
        return EXIT_OK if exc.code == 0 else EXIT_USAGE
    if a.compare:
        return compare_file(a.compare, out)
    data_dir = Path(data_dir) if data_dir else default_data_dir()
    bus = None
    try:
        try:
            bus = bus_factory(a.port)
        except Exception as exc:
            out(f'无法打开串口 {a.port}：{exc}')
            return EXIT_USAGE
        audit = Audit(bus, a.port, out)
        audit.run(ids)
        audit.report()
        code = EXIT_OK if audit.ok() else EXIT_FAIL
        if a.fix:
            fixed = fix(audit, data_dir, stdin, out)
            if fixed is None:
                code = EXIT_USAGE
            else:
                out('修改后：' + ('全部通过。' if audit.ok() else '仍有未通过项。'))
                code = EXIT_OK if audit.ok() and fixed else EXIT_FAIL
        path = Path(a.out) if a.out else data_dir / f'audit-{time.strftime("%Y%m%d-%H%M%S")}.json'
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(audit.to_json(), ensure_ascii=False, indent=2))
            out(f'体检记录：{path}')
        except OSError as exc:
            out(f'体检记录保存失败：{exc}')
            return EXIT_USAGE
        return code
    except KeyboardInterrupt:
        out('')
        return EXIT_INTERRUPT
    except (OSError, feetech.BusError) as exc:
        out(f'总线错误：{exc}')
        return EXIT_USAGE
    finally:
        if bus is not None:
            try:
                bus.close()
            except Exception:
                pass


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(EXIT_INTERRUPT)
