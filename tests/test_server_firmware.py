"""펌웨어(robot_base.ino 실제 코드) + robot_server.py 통합 시험. 부품·브라우저 없이 macOS/Linux, g++ 필요.

tests/firmware_sim.cpp 를 컴파일해
  1. 시나리오 5개 (정상, 급후진, 배선 실수 3가지)
  2. 실시간 가상 로봇(가상 시리얼 포트)에 서버를 붙여 웹 페이지와 같은 HTTP 로 조종하고,
     펌웨어가 받은 명령·바퀴 속도·안전 정지·고장 표시를 확인한다.
  python3 -m pytest tests -q
"""
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.request

import pytest

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
pytestmark = pytest.mark.skipif(sys.platform == 'win32' or not shutil.which('g++'), reason='g++, pty 필요')


@pytest.fixture(scope='module')
def fwsim(tmp_path_factory):
    exe = str(tmp_path_factory.mktemp('fw') / 'fwsim')
    subprocess.run(['g++', '-std=c++14', '-O1', '-o', exe, os.path.join(ROOT, 'tests', 'firmware_sim.cpp')],
                   check=True)
    return exe


@pytest.mark.parametrize('scenario', ['nominal', 'reversal', 'motor', 'enc', 'mirrored'])
def test_firmware_scenarios(fwsim, scenario):
    r = subprocess.run([fwsim, scenario], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout


# ---------------- 가상 로봇 + 서버 ----------------
class Rig:
    def __init__(self, fwsim, tmp_path, wiring=None):
        link = str(tmp_path / 'vrobot')
        self.sim = subprocess.Popen([fwsim, 'pty', '--link', link, '--tau', '0.3'] +
                                    (['--wiring', wiring] if wiring else []), stdout=subprocess.PIPE, text=True)
        self.sim.stdout.readline()
        self.state = {}
        threading.Thread(target=self._read, daemon=True).start()
        with socket.socket() as s:
            s.bind(('127.0.0.1', 0))
            self.http = s.getsockname()[1]
        self.srv = subprocess.Popen([sys.executable, os.path.join(ROOT, 'robot_server.py'), '--port', link,
                                     '--no-lidar', '--host', '127.0.0.1', '--http-port', str(self.http)],
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        for _ in range(50):
            try:
                urllib.request.urlopen(self.url('/api/hello'), timeout=1)
                break
            except OSError:
                time.sleep(0.1)
        time.sleep(2.3)                    # 서버가 Uno 리셋을 기다린 뒤 송신 시작

    def _read(self):
        for line in self.sim.stdout:
            if line.startswith('{'):
                self.state = json.loads(line)

    def url(self, path):
        return f'http://127.0.0.1:{self.http}{path}'

    def post(self, path, **obj):
        req = urllib.request.Request(self.url(path), data=json.dumps(obj).encode(),
                                     headers={'Content-Type': 'application/json'})
        return json.load(urllib.request.urlopen(req, timeout=2))

    def drive(self, v, w, secs, cid='me'):
        """웹 페이지처럼 0.1 s 마다 명령. 마지막 응답을 돌려준다."""
        t_end, r = time.time() + secs, None
        while time.time() < t_end:
            r = self.post('/api/cmd', id=cid, v=v, w=w)
            time.sleep(0.1)
        return r

    def status(self):
        with urllib.request.urlopen(self.url('/api/events'), timeout=3) as r:
            ev = None
            for raw in r:
                line = raw.decode().strip()
                if line.startswith('event:'):
                    ev = line.split(':', 1)[1].strip()
                elif line.startswith('data:') and ev == 'status':
                    return json.loads(line[5:])

    def wait(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.state and pred(self.state):
                return time.time() - t0
            time.sleep(0.01)
        return None

    def close(self):
        for p in (self.srv, self.sim):
            if p.poll() is None:
                p.terminate()
                p.wait(timeout=5)


@pytest.fixture
def rig(fwsim, tmp_path):
    r = Rig(fwsim, tmp_path)
    yield r
    r.close()


def test_drive_turn_clamp_and_view_only(rig):
    assert rig.post('/api/cmd', id='me', v=0.2, w=0)['ok'] is False      # 조종권 없음 → 거부
    assert rig.post('/api/take', id='me')['ok']
    rig.drive(0.2, 0.0, 2.0)
    s = rig.state
    assert s['cmd'] == [0.2, 0.0]
    assert s['v'] == pytest.approx([0.2, 0.2], abs=0.01)                  # 펌웨어 PI 가 두 바퀴를 0.2 m/s 로
    assert s['pose'][0] > 0.2 and abs(s['pose'][2]) < 1                    # 앞(+x)으로 직진
    rig.drive(0.0, 0.5, 2.0)                                               # 제자리 좌회전
    s = rig.state
    assert s['v'] == pytest.approx([-0.075, 0.075], abs=0.01)
    th = s['pose'][2]
    rig.drive(0.0, 0.5, 0.5)
    assert rig.state['pose'][2] > th                                       # 반시계 (왼쪽)
    rig.drive(5.0, -9.0, 0.3)                                              # 범위 밖 → 서버가 제한
    assert rig.state['cmd'] == [0.3, -1.0]
    assert rig.post('/api/cmd', id='other', v=0.1, w=0)['ok'] is False    # 다른 기기는 보기 전용
    st = rig.status()
    assert st['ard']['counts'] is not None and st['ard']['fault'] is None


def test_watchdog_halt_latch_and_server_death(rig):
    rig.post('/api/take', id='me')
    rig.drive(0.2, 0.0, 1.5)
    assert rig.state['cmd'] == [0.2, 0.0]
    # 와이파이 끊김: 명령이 안 옴 → 서버가 0.5 s 뒤 정지
    dt = rig.wait(lambda s: s['cmd'] == [0, 0], 2.0)
    assert dt is not None and dt < 0.8
    # 늦게 도착한 옛 명령 → 출발 안 함 (halted)
    r = rig.drive(0.2, 0.0, 0.5)
    assert r['ok'] and r['halted']
    assert rig.state['cmd'] == [0, 0]
    # 0 을 한 번 보내면 다시 조종 가능
    rig.drive(0.0, 0.0, 0.2)
    r = rig.drive(0.2, 0.0, 0.5)
    assert r['halted'] is False and rig.state['cmd'] == [0.2, 0.0]
    # 서버가 죽음 (정지 명령도 못 보냄) → 펌웨어 500 ms 타임아웃
    rig.srv.send_signal(signal.SIGKILL)
    dt = rig.wait(lambda s: s['cmd'] == [0, 0] and s['pwm'] == [0, 0], 2.0)
    assert dt is not None and dt < 0.8


def test_miswired_wheel_is_stopped_and_reported(fwsim, tmp_path):
    rig = Rig(fwsim, tmp_path, wiring='motor')         # 오른쪽 모터선만 반대 → 보호가 없으면 폭주
    try:
        rig.post('/api/take', id='me')
        rig.drive(0.05, 0.0, 3.0)
        s = rig.state
        assert s['fault'] == 'R' and s['pwm'] == [0, 0]
        assert rig.status()['ard']['fault'] == 'E DIR R'
        rig.drive(0.2, 0.0, 1.0)                        # 고장 뒤 명령은 무시 (리셋까지)
        assert rig.state['pwm'] == [0, 0]
    finally:
        rig.close()
