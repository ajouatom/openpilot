import os
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest

from openpilot.selfdrive.car import card


SERVICES = ['pandaStates', 'carControl', 'onroadEvents', 'carrotMan', 'longitudinalPlan', 'radarState', 'modelV2',
            'drivingModelData', 'xiaogeVision', 'customReservedRawData2', 'liveParameters', 'livePose', 'selfdriveState', 'lateralPlan',
            'carrotNavi']


@pytest.mark.parametrize('previous', [None, '0', '1'])
@pytest.mark.parametrize('fail', [False, True])
def test_card_submaster_scopes_preallocation(monkeypatch, previous, fail):
  if previous is None:
    monkeypatch.delenv('MSGQ_PREALLOC', raising=False)
  else:
    monkeypatch.setenv('MSGQ_PREALLOC', previous)

  result = object()

  def construct(services, *, inline_recv):
    assert services == SERVICES
    assert inline_recv is True
    assert os.environ['MSGQ_PREALLOC'] == ('1' if previous is None else previous)
    if fail:
      raise OSError('socket setup failed')
    return result

  monkeypatch.setattr(card.messaging, 'SubMaster', construct)
  if fail:
    with pytest.raises(OSError, match='socket setup failed'):
      card.card_submaster()
  else:
    assert card.card_submaster() is result
  assert os.environ.get('MSGQ_PREALLOC') == previous


@pytest.mark.skipif(not Path('/proc/self/smaps').is_file(), reason='requires Linux per-mapping RSS')
def test_card_prefaults_only_its_subscriber_mappings(monkeypatch):
  monkeypatch.delenv('MSGQ_PREALLOC', raising=False)
  monkeypatch.delenv('CEREAL_FAKE', raising=False)
  with TemporaryDirectory(prefix='msgq_', dir='/dev/shm') as root:
    monkeypatch.setenv('OPENPILOT_PREFIX', Path(root).name.removeprefix('msgq_'))
    pub = card.messaging.pub_sock('modelV2')
    sm = card.card_submaster()
    other = card.messaging.sub_sock('modelV2')

    # File residency alone cannot tell which reader has populated its page table.
    full, sparse = [], []
    with open('/proc/self/smaps', errors='replace') as mappings:
      for line in mappings:
        if root + '/' in line:
          path = Path(line.split()[-1])
          for field in mappings:
            if field.startswith('Rss:'):
              (full if int(field.split()[1]) * 1024 >= path.stat().st_size else sparse).append(path.name)
              break
    assert sorted(full) == sorted(SERVICES)
    assert sparse == ['modelV2', 'modelV2']  # publisher and subsequent ordinary subscriber

    for frame in (1, 2):
      msg = card.messaging.new_message('modelV2', valid=True)
      msg.modelV2.frameId = frame
      pub.send(msg.to_bytes())
    sm.update(0)
    assert sm.updated['modelV2'] and sm['modelV2'].frameId == 2
    assert [card.messaging.recv_one_or_none(other).modelV2.frameId for _ in range(2)] == [1, 2]
