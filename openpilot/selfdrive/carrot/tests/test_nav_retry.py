import asyncio

import pytest
from aiohttp import WSMsgType
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.carrot_navi import CarrotNaviReceiver, ControlOwner, create_app
from openpilot.selfdrive.carrot.tests.test_carrot_navi import requirements_query


def test_adaptive_is_short_lived_scoped_and_render_only():
  state = ControlOwner()
  source = ("phone", "1")
  for now in [2, 5, 10]:
    assert not state.reduced(source, now)
    state.finished(source, now, 1., True)
  assert state.reduced(source, 11)
  assert not state.reduced(("other", "1"), 11)
  assert not state.reduced(source, 55)
  state.finished(source, 44, 30., True)
  assert not state.reduced(source, 45)
  r = CarrotNaviReceiver()
  a = r.negotiate(requirements_query(), "1")
  b = r.negotiate(requirements_query(), "1", low_rate=True)
  for x, y in zip(a["streams"], b["streams"], strict=True):
    if x["kind"] == "render":
      assert (y["params"]["fps"], y["params"]["h264_bitrate_kbps"]) == (5, 1500)
    else:
      assert x["params"] == y["params"]
  assert r.health()["map_hz"] == 10 and r.health()["session_map_hz"] == 5
  r.negotiate(requirements_query(), "1")
  assert r.health()["session_map_hz"] == 10


@pytest.mark.asyncio
async def test_delayed_item_cannot_change_new_stream_or_set_error():
  receiver = CarrotNaviReceiver()
  async with TestClient(TestServer(create_app(receiver))) as client:
    ws = await client.ws_connect("/api/navi/ws/v2/control/test")
    await ws.send_json(requirements_query())
    prev = await ws.receive_json()
    await ws.send_json(requirements_query())
    current = await ws.receive_json()
    for kind, name in (("json", "vehicle"), ("render", "map_main")):
      item = await client.ws_connect(f"/api/navi/ws/v2/{kind}/{prev['session_id']}/{name}")
      msg = await asyncio.wait_for(item.receive(), 2)
      assert msg.type == WSMsgType.TEXT
      import json
      error = json.loads(msg.data)
      assert error["type"] == "protocol_error" and error["message"] == "stale v2 session"
      msg = await asyncio.wait_for(item.receive(), 2)
      assert msg.type == WSMsgType.CLOSE and msg.data == 1008
      await item.close()
    health = await (await client.get("/health")).json()
    assert health["session_id"] == current["session_id"] and not health.get("error")
    assert health["stream_totals"]["obsolete_item"] == 2
    assert not health["item_connections"] and not ws.closed
    await ws.close()


@pytest.mark.asyncio
async def test_broken_transports_reduce_only_reconnection():
  async with TestClient(TestServer(create_app())) as client:
    for i in range(4):
      ws = await client.ws_connect("/api/navi/ws/v2/control/test")
      await ws.send_json(requirements_query())
      reply = await ws.receive_json(timeout=2)
      render = next(x for x in reply['streams'] if x['kind'] == 'render')
      assert render['params']['fps'] == (10 if i < 3 else 5)
      if i == 3:
        await ws.close()
        break
      ws._response.connection.transport.abort()
      await ws.close()
      for _ in range(30):
        if not (await (await client.get('/health')).json())['control_connected']:
          break
        await asyncio.sleep(.01)
