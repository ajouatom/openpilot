# Runs only under device-queue.sh, in its private mount, network and PID namespaces.
import json
import mmap
import os
import shutil
import socket
import struct
import subprocess
import sys
import time

collector, publisher, work = sys.argv[1:]
services = ['carState', 'controlsState', 'deviceState', 'roadCameraState',
            'liveCalibration', 'uiDebug', 'selfdriveState', 'carrotMan',
            'modelV2', 'radarState', 'carControl', 'longitudinalPlan', 'accelerometer']
assert os.getpid() == 1 and not os.path.exists('/TICI')


def mount(*args):
  subprocess.run(['/usr/bin/mount', *args], check=True)


mount('-t', 'tmpfs', '-o', 'nodev,nosuid,noexec', 'tmpfs', '/dev/shm')
mount('-t', 'tmpfs', 'tmpfs', work)
prefix = os.path.basename(work)
private = '/dev/shm/msgq_' + prefix
os.mkdir(private, 0o700)
source = subprocess.Popen([publisher], env={'OPENPILOT_PREFIX': prefix}, text=True,
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE)
assert source.stdout.readline() == 'ready\n'


def send(command):
  source.stdin.write(command + '\n')
  source.stdin.flush()
  return source.stdout.readline().strip()


# Its mappings follow the files to the names that a vehicle uses.
queue = '/dev/shm/msgq_{}'.format
for name in services:
  os.rename(private + '/' + name, queue(name))

root = work + '/root'
run = root + '/run'
os.makedirs(run)
for name in ['usr', 'proc', 'dev/shm']:
  os.makedirs(root + '/' + name)
  mount('--rbind', '/' + name, root + '/' + name)
for name in ['lib', 'lib64', 'bin']:
  os.symlink('usr/' + name, root + '/' + name)
shutil.copy(collector, root + '/collector')
os.chmod(root + '/collector', 0o700)


def start(*args, prefix=None):
  env = {} if prefix is None else {'OPENPILOT_PREFIX': prefix}
  return subprocess.Popen(['/collector', *args], env=env, text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                          preexec_fn=lambda: (os.chroot(root), os.chdir('/run')))


def refused(*args, **kwargs):
  child = start(*args, **kwargs)
  assert child.wait(5) != 0
  assert child.stdout.read() == ''
  assert slots() == [0] * len(services)


def slots():
  return [int(value) for value in send('slots').split()]


def until(predicate, message):
  end = time.monotonic() + 5
  while not predicate():
    assert time.monotonic() < end, message
    time.sleep(0.02)


receiver = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
receiver.bind(run + '/capture.sock')
receiver.settimeout(2)

# Not a device, then a device without the explicit request or with another prefix.
refused('--reattach', '--device-queue')
for marker in ['TICI', 'AGNOS']:
  open(root + '/' + marker, 'w').close()
refused()
refused('--device-queue')
refused('--manager-state', '--device-queue')
refused('--reattach', '--device-queue', prefix='other')
idle = start('--reattach')
assert idle.stdout.readline() == 'ready\n'
time.sleep(0.3)
assert slots() == [0] * len(services)
idle.stdin.close()
assert idle.wait(5) == 0

# One publisher has not started, and one queue is almost full of other readers.
READERS = 40
missing, crowded = queue('carrotMan'), queue('uiDebug')
os.rename(missing, missing + '.held')
with open(crowded, 'r+b') as file:
  header = mmap.mmap(file.fileno(), 8 * 3 * (READERS + 1))
header[:8] = struct.pack('<Q', READERS - 2)
child = start('--reattach', '--manager-state', '--device-queue')
assert child.stdout.readline() == 'ready\n'
until(lambda: slots() == [1, 1, 1, 1, 1, READERS - 2, 1, 0, 1, 1, 1, 1, 1], 'unexpected readers')
heartbeat = queue('managerState')
for name in [missing, heartbeat]:
  assert not os.path.exists(name), 'a reader must never create a queue'
send('live')
seen = {}
while len(seen) < 6:
  sample = json.loads(receiver.recv(1 << 18))['sample']
  assert sample['valid']
  seen[next(iter(sample['value']))] = True

header[:8] = struct.pack('<Q', 0)
os.rename(missing + '.held', missing)
os.rename(private + '/managerState', heartbeat)
until(lambda: slots() == [1] * len(services) and send('manager') == '1', 'late publishers were not joined')
send('live')
while 'ManagerState' not in (sample := json.loads(receiver.recv(1 << 18))):
  pass
assert sample['ManagerState']['valid']
assert child.poll() is None
child.stdin.close()
assert child.wait(5) == 0
assert slots() == [0] * len(services) and send('manager') == '0'
source.stdin.close()
assert source.wait(5) == 0
print('Device queue: explicit selection, vehicle names, absent publisher, spare slots and release passed')
