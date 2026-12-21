import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import stock_boot as b

CONF = b'TIMEOUT 30\nDEFAULT main\nLABEL main\n APPEND root=/dev/mmcblk0p1 ro\nLABEL backup\n APPEND root=bak debug\n'
CMD = 'root=/dev/mmcblk0p1 ro'
DATA = 'opt/carrot-jetlink/'
EFI = 'sys/firmware/efi/efivars/'


@pytest.fixture
def sd(tmp_path):
  for path, value in {
    DATA+'current/SOURCE_COMMIT': 'b'*40,
    DATA+'boot-update-required': 'enabled',
    DATA+'updater/update_host.py': 'stock',
    'proc/sys/kernel/random/boot_id': 'now',
    'proc/cmdline': CMD,
    'run/carrot-jetlink-boot-ready.json': json.dumps(dict(boot_id='now', source_commit='b'*40)),
    'sys/class/dmi/id/bios_version': b.BIOS,
    'proc/device-tree/compatible': 'nvidia,p3768-0000+p3767-0005-super\0',
    'etc/carrot-jetlink-protected.json': '{}',
    'run/carrot-storage.json': '{"state":"protected","system_read_only":true}',
  }.items():
    file = tmp_path/path
    file.parent.mkdir(parents=True,exist_ok=True)
    file.write_bytes(value.encode())
  (tmp_path/EFI).mkdir(parents=True)
  return tmp_path


@pytest.mark.parametrize('path,value', [
  (DATA+'updater/update_host.py','--read-cache-only'),
  (DATA+'updates/transaction.json',''), (DATA+'updates/pending.json',''), (DATA+'updates/disable-stock-boot',''),
  ('proc/cmdline',CMD+' carrot.fast=sdB20'), ('proc/cmdline','root=/dev/nvme0n1p1'), ('proc/cmdline',CMD+' carrot.sdrcm'),
  ('sys/class/dmi/id/bios_version','BGuard2'), ('proc/device-tree/compatible','other'),
  (EFI+'BootNext-guid',''), (EFI+'BootChainFwNext-guid',''), (EFI+'BootChainFwStatus-guid',''),
  ('proc/sys/kernel/random/boot_id','restarted'), (DATA+'current/SOURCE_COMMIT','a'*40),
  ('run/carrot-storage.json','{}'), ('run/carrot-jetlink-boot-ready.json','broken')])
def test_supported(sd,path,value):
  assert b.supported(sd)
  (sd/path).parent.mkdir(exist_ok=True,parents=True)
  (sd/path).write_bytes(value.encode())
  assert not b.supported(sd)


def test_default_only_and_repeat():
  result = b.menu(CONF)
  assert result == CONF.replace(b'TIMEOUT 30',b'TIMEOUT 10').replace(b' ro\n',b' ro quiet\n')
  assert b.menu(result)==result
  assert b.menu(CONF.replace(b'30',b'0')).startswith(b'TIMEOUT 0\n')


@pytest.mark.parametrize('data',[b'',CONF+b'LABEL main\n',CONF+b'DEFAULT backup\n',CONF+b'INCLUDE other\n',
                                CONF.replace(b' ro',b' debug'),CONF.replace(b'mmcblk0p1',b'nvme0n1p1')])
def test_nonstandard_menu(data):
  with pytest.raises(ValueError):
    b.menu(data)


def mock_store(monkeypatch):
  monkeypatch.setattr(b,'store',lambda p,raw,mode=0o600: p.write_bytes(raw))
  monkeypatch.setattr(os,'ST_RDONLY',1,raising=False)


def test_readonly_menu(tmp_path, monkeypatch):
  mock_store(monkeypatch)
  path=tmp_path/'extlinux.conf'
  path.write_bytes(CONF)
  monkeypatch.setattr(os,'statvfs',lambda p:SimpleNamespace(f_flag=1),raising=False)
  assert 'read-only' in b.configure_menu(tmp_path,False,path)
  assert path.read_bytes()==CONF and not (tmp_path/'extlinux.before').exists()


def test_restore_and_no_clobber(tmp_path,monkeypatch):
  mock_store(monkeypatch)
  monkeypatch.setattr(os,'statvfs',lambda p:SimpleNamespace(f_flag=0),raising=False)
  path=tmp_path/'extlinux.conf'
  path.write_bytes(CONF)
  assert b.configure_menu(tmp_path,False,path)=='updated'
  modified=path.read_bytes()+b'# user\n'
  path.write_bytes(modified)
  assert b.configure_menu(tmp_path,True,path)=='unchanged' and path.read_bytes()==modified
  path.write_bytes(b.menu(CONF))
  assert b.configure_menu(tmp_path,True,path)=='restored' and path.read_bytes()==CONF


@pytest.mark.parametrize('start',[None,0,1,2,5,10])
def test_uefi_backup_and_restore(start,tmp_path,monkeypatch):
  mock_store(monkeypatch)
  vals=[start]
  def status(cmd,**kw):
    assert cmd==[b.EFI]
    return f'BootCurrent: 0001\nTimeout: {vals[-1]} seconds\n'
  def run(cmd,**kw):
    assert cmd[:2]==[b.EFI,'-t']
    assert (tmp_path/'timeout-before').read_bytes()==b'5'
    vals.append(int(cmd[-1]))
  monkeypatch.setattr(b.subprocess,'check_output',status)
  monkeypatch.setattr(b.subprocess,'run',run)
  b.configure_wait(tmp_path,False)
  b.configure_wait(tmp_path,False)
  b.configure_wait(tmp_path,True)
  assert vals==([5,1,5] if start==5 else [start])


def test_no_retry_on_uncertain_write(tmp_path,monkeypatch):
  mock_store(monkeypatch)
  monkeypatch.setattr(b,'timeout',lambda:5)
  calls=[]
  monkeypatch.setattr(b.subprocess,'run',lambda cmd,**kw:calls.append(cmd))
  with pytest.raises(ValueError):
    b.configure_wait(tmp_path,False)
  b.configure_wait(tmp_path,False)
  assert calls==[[b.EFI,'-t','1']]
