#!/usr/bin/env python3
"""VESC CAN 연결 점검 (수신 전용, 표준 라이브러리만 사용).

  python3 src/vesc_can_odometry/tools/can_check.py   # CANable 자동 탐색 (/dev/ttyACM*), 500 kbps, 5초
  python3 can_check.py --device /dev/ttyACM1 --seconds 10
  python3 can_check.py --backend socketcan --interface can0

auto_drive / vehicle_dynamics 를 끄고 실행한다 (CAN 어댑터는 한 프로그램만 열 수 있음).
VESC에는 아무것도 보내지 않는다 (SLCAN 어댑터 설정 명령만 보냄).
"""
import argparse
import glob
import os
import select
import socket
import struct
import subprocess
import sys
import termios
import time
import tty

STATUS_NAMES = {9: 'STATUS 1 (ERPM/전류/duty)', 14: 'STATUS 2 (Ah)', 15: 'STATUS 3 (Wh)',
                16: 'STATUS 4 (온도/입력전류)', 27: 'STATUS 5 (타코/전압)', 58: 'STATUS 6 (ADC/PPM)'}
SLCAN_SPEED = {10000: 'S0', 20000: 'S1', 50000: 'S2', 100000: 'S3', 125000: 'S4',
               250000: 'S5', 500000: 'S6', 750000: 'S7', 1000000: 'S8'}


def ok(text):
    print('  [OK]   ' + text)


def bad(text):
    print('  [문제] ' + text)


def info(text):
    print('         ' + text)


def holders(path):
    """이 장치를 열고 있는 다른 프로세스 [(pid, 이름)]."""
    target = os.path.realpath(path)
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        if int(pid) == os.getpid():
            continue
        try:
            for fd in os.listdir('/proc/%s/fd' % pid):
                if os.path.realpath('/proc/%s/fd/%s' % (pid, fd)) == target:
                    with open('/proc/%s/cmdline' % pid, 'rb') as stream:
                        cmd = stream.read().replace(b'\0', b' ').decode(errors='replace').strip()
                    found.append((int(pid), cmd[:120]))
                    break
        except OSError:
            continue
    return found


def decode(arbitration_id, data):
    """VESC 상태 메시지 → (컨트롤러 번호, 패킷 번호, 값 dict) 또는 None."""
    controller, packet = arbitration_id & 0xFF, (arbitration_id >> 8) & 0xFF
    values = None
    if packet == 9 and len(data) >= 8:
        erpm, current, duty = struct.unpack('>ihh', data[:8])
        values = {'ERPM': erpm, '모터전류A': current / 10.0, 'duty': duty / 1000.0}
    elif packet == 16 and len(data) >= 8:
        fet, motor, current_in, _ = struct.unpack('>hhhh', data[:8])
        values = {'FET온도C': fet / 10.0, '모터온도C': motor / 10.0, '입력전류A': current_in / 10.0}
    elif packet == 27 and len(data) >= 6:
        tacho, voltage = struct.unpack('>ih', data[:6])
        values = {'타코': tacho, '입력전압V': voltage / 10.0}
    elif packet in STATUS_NAMES:
        values = {}
    return None if values is None else (controller, packet, values)


# ---------------------------------------------------------------- SLCAN (CANable 2 기본 펌웨어)
class Slcan:
    def __init__(self, device, bitrate):
        self.device, self.bitrate, self.fd, self.buffer, self.errors = device, bitrate, None, b'', 0

    def command(self, text, wait=0.05):
        os.write(self.fd, text.encode() + b'\r')
        end, reply = time.monotonic() + wait, b''
        while time.monotonic() < end:
            r, _, _ = select.select([self.fd], [], [], max(0.0, end - time.monotonic()))
            if r:
                try:
                    reply += os.read(self.fd, 256)
                except BlockingIOError:
                    pass
        return reply

    def open(self):
        self.fd = os.open(self.device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self.command('C')
        version = self.command('V', 0.2).replace(b'\r', b' ').decode(errors='replace').replace('\x07', '<오류>').strip()
        speed = SLCAN_SPEED[self.bitrate]
        replies = [self.command(c) for c in (speed, 'Z0', 'O')]
        termios.tcflush(self.fd, termios.TCIFLUSH)
        return version, [b'\x07' in r for r in replies]

    def read(self, timeout):
        frames = []
        r, _, _ = select.select([self.fd], [], [], timeout)
        if not r:
            return frames
        try:
            chunk = os.read(self.fd, 4096)
        except BlockingIOError:
            return frames
        if not chunk:
            raise OSError('어댑터 연결이 끊김')
        self.buffer += chunk
        *lines, self.buffer = self.buffer.replace(b'\n', b'\r').split(b'\r')
        for raw in lines:
            line = raw.replace(b'\x07', b'')
            if b'\x07' in raw:
                self.errors += 1
            if not line or line[:1] not in (b't', b'T'):
                continue
            try:
                ext = line[:1] == b'T'
                n = 8 if ext else 3
                can_id, dlc = int(line[1:1 + n], 16), int(line[1 + n:2 + n], 16)
                data = bytes.fromhex(line[2 + n:2 + n + 2 * dlc].decode())
                if len(data) != dlc:
                    raise ValueError
                frames.append((ext, can_id, data))
            except ValueError:
                self.errors += 1
        return frames

    def close(self):
        if self.fd is not None:
            try:
                os.write(self.fd, b'C\r')
            except OSError:
                pass
            os.close(self.fd)
            self.fd = None


# ---------------------------------------------------------------- SocketCAN
class SocketCan:
    def __init__(self, interface):
        self.interface, self.sock, self.errors = interface, None, 0

    def open(self):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind((self.interface,))
        self.sock.setblocking(False)

    def read(self, timeout):
        frames = []
        r, _, _ = select.select([self.sock], [], [], timeout)
        while r:
            try:
                raw = self.sock.recv(16)
            except BlockingIOError:
                break
            can_id, dlc, data = struct.unpack('=IB3x8s', raw)
            frames.append((bool(can_id & 0x80000000), can_id & 0x1FFFFFFF, data[:dlc]))
        return frames

    def close(self):
        if self.sock:
            self.sock.close()


def check_socketcan_link(interface):
    path = '/sys/class/net/%s' % interface
    if not os.path.isdir(path):
        bad('%s 인터페이스가 없음 (candleLight 펌웨어 + gs_usb 필요, 기본 CANable 2는 --backend slcan)' % interface)
        return False
    with open(path + '/operstate') as stream:
        state = stream.read().strip()
    detail = ''
    try:
        detail = subprocess.run(['ip', '-details', 'link', 'show', interface], capture_output=True, text=True).stdout
    except OSError:
        pass
    words = detail.split()
    for key in ('bitrate', 'state'):
        if key in words[:-1]:
            info('%s %s' % (key, words[words.index(key) + 1]))
    if state not in ('up', 'unknown'):
        bad('%s 가 내려가 있음 → sudo ip link set %s up type can bitrate 500000' % (interface, interface))
        return False
    for word in ('BUS-OFF', 'ERROR-PASSIVE'):
        if word in detail:
            bad('%s 상태 %s: 배선·종단 저항(120Ω)·속도 확인' % (interface, word))
    ok('%s 열림 가능 상태 (%s)' % (interface, state))
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--backend', choices=('auto', 'slcan', 'socketcan'), default='auto')
    parser.add_argument('--device', default='', help='SLCAN 장치 (기본: /dev/ttyACM* 자동)')
    parser.add_argument('--interface', default='can0', help='SocketCAN 인터페이스')
    parser.add_argument('--bitrate', type=int, default=500000)
    parser.add_argument('--seconds', type=float, default=5.0)
    args = parser.parse_args()

    print('== 1. 어댑터 찾기')
    acm = sorted(glob.glob('/dev/ttyACM*'))
    backend = args.backend
    if backend == 'auto':
        backend = 'slcan' if (args.device or acm) else 'socketcan'
    if backend == 'slcan':
        if args.bitrate not in SLCAN_SPEED:
            bad('지원하지 않는 속도 %d' % args.bitrate)
            return 1
        device = args.device or (acm[0] if acm else '')
        if not device or not os.path.exists(device):
            bad('CANable 장치가 없음 (ls /dev/ttyACM*). USB 연결·케이블 확인')
            usb = subprocess.run(['lsusb'], capture_output=True, text=True).stdout if os.path.exists('/usr/bin/lsusb') else ''
            for line in usb.splitlines():
                if any(k in line.lower() for k in ('canable', '1d50:606f', 'openmoko', 'stm', '0483:')):
                    info('lsusb: ' + line)
            return 1
        ok('장치 %s (후보: %s)' % (device, ', '.join(acm) or '-'))
        busy = holders(device)
        if busy:
            for pid, cmd in busy:
                bad('다른 프로그램이 사용 중: pid %d  %s' % (pid, cmd))
            info('auto_drive / vehicle_dynamics 를 끄고 다시 실행')
            return 1
        if not os.access(device, os.R_OK | os.W_OK):
            bad('권한 없음 → sudo usermod -aG dialout $USER 후 다시 로그인 (또는 sudo 로 실행)')
            return 1
        bus = Slcan(device, args.bitrate)
        print('== 2. 어댑터 응답')
        try:
            version, errors = bus.open()
        except OSError as error:
            bad('열기 실패: %s' % error)
            return 1
        if version:
            ok('버전 응답: %s' % version)
        else:
            bad('V 명령 응답 없음 (SLCAN 펌웨어가 아닐 수 있음: candleLight면 --backend socketcan)')
        if any(errors):
            bad('설정 명령 거부 (속도/열기): %s' % errors)
        else:
            ok('%d bps로 버스 열기' % args.bitrate)
    else:
        if not check_socketcan_link(args.interface):
            return 1
        bus = SocketCan(args.interface)
        print('== 2. 소켓 열기')
        try:
            bus.open()
        except OSError as error:
            bad('열기 실패: %s' % error)
            return 1
        ok('%s 바인드' % args.interface)

    print('== 3. %.0f초 동안 수신' % args.seconds)
    counts, latest, other, total = {}, {}, 0, 0
    start = first = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            for ext, can_id, data in bus.read(0.2):
                total += 1
                result = decode(can_id, data) if ext else None
                if not result:
                    other += 1
                    continue
                controller, packet, values = result
                counts[(controller, packet)] = counts.get((controller, packet), 0) + 1
                latest.setdefault(controller, {}).update(values)
            if total == 0 and time.monotonic() - first > 1.0:
                sys.stdout.write('\r         수신 대기 중... %.0f s' % (time.monotonic() - start))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    except OSError as error:
        bad('수신 중 오류: %s' % error)
    finally:
        bus.close()
    elapsed = max(1e-3, time.monotonic() - start)
    print('')

    print('== 4. 결과')
    print('  전체 프레임 %d개 (%.1f개/s), VESC 상태 아닌 프레임 %d개, 해석 오류 %d개' % (total, total / elapsed, other, bus.errors))
    if total == 0:
        bad('CAN 프레임이 하나도 없음')
        info('· VESC 전원·CAN H/L 배선 (H↔H, L↔L) · 버스 양 끝 120Ω 종단 (CANable 종단 점퍼)')
        info('· VESC Tool CAN 속도 = %d bps 인지 (App Settings → General → CAN Baud Rate)' % args.bitrate)
        info('· VESC Tool CAN 상태 메시지 켜짐 (App Settings → General → CAN Status Message Mode/Rate)')
        return 1
    if not counts:
        bad('프레임은 오는데 VESC 상태 메시지가 아님 → VESC CAN Status Message 설정 확인')
        return 1
    for controller in sorted(latest):
        print('  VESC 번호 %d:' % controller)
        for (c, packet), n in sorted(counts.items()):
            if c == controller:
                print('     %6.1f Hz  %s' % (n / elapsed, STATUS_NAMES.get(packet, packet)))
        print('     최근값: ' + ', '.join('%s=%s' % kv for kv in latest[controller].items()))
    status1 = {c: n / elapsed for (c, p), n in counts.items() if p == 9}
    if not status1:
        bad('STATUS 1 (ERPM) 이 없음 → VESC Tool에서 STATUS 1 방송 켜기')
        return 1
    for controller, hz in sorted(status1.items()):
        if hz < 20:
            bad('VESC %d STATUS 1 %.1f Hz: 너무 느림 (오도메트리용 50~200 Hz 권장)' % (controller, hz))
        else:
            ok('VESC %d STATUS 1 %.1f Hz' % (controller, hz))
    ids = sorted(status1)
    extra = ''
    if backend == 'slcan' and bus.device != '/dev/ttyACM0':
        extra += ' slcan_channel:=%s' % bus.device
    if backend == 'socketcan':
        extra += ' can_backend:=socketcan can_interface:=%s' % args.interface
    if len(ids) > 1:   # 자동 선택은 처음 본 VESC를 쓰므로 여러 대면 번호를 정해 준다
        extra += ' can_controller_id:=<구동 VESC 번호>'
        info('VESC가 여러 대: %s → can_controller_id 로 구동 VESC를 지정' % ids)
    ok('auto_drive 실행 인자: erpm_source:=can%s  (VESC 번호 %s는 자동 선택)' % (extra, ids[0] if len(ids) == 1 else ids))
    return 0


if __name__ == '__main__':
    sys.exit(main())
