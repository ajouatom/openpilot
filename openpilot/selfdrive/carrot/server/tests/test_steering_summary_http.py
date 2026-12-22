import asyncio
from types import SimpleNamespace
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.server.tests.test_assistant_settings_http import load_routes
from openpilot.selfdrive.modeld import steering_summary
from tools.jetlink.study.score import Comparison, document


def test_local_offroad_export(monkeypatch):
  routes = load_routes("params")
  flags = {"IsOffroad": True}
  app = web.Application()
  app["params"] = SimpleNamespace(get_bool=lambda k: flags.get(k, False))
  routes.register(app)

  async def exercise():
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url("/")).rstrip("/")
      headers = {"Origin": origin, "X-Carrot-Study": "download"}

      async def request(**extra):
        return await client.post("/api/steering_summary", headers={**headers, **extra})

      assert (await request()).status == 403
      flags["CarrotResearchMode"] = True
      assert (await request(Origin="https://example.com")).status == 403
      assert (await request(**{"X-Forwarded-For": "10.0.0.3"})).status == 403
      assert (await request(**{"X-Carrot-Study": ""})).status == 403
      flags["IsOnroad"] = True
      assert (await request()).status == 409
      flags["IsOnroad"] = False
      monkeypatch.setattr(steering_summary, "export_summary", lambda _: None)
      assert (await request()).status == 404
      c = Comparison()
      c.stats[0][0] = 1
      monkeypatch.setattr(steering_summary, "export_summary", lambda _: document(c.stats))
      result = await request()
      assert result.status == 200 and result.headers['Cache-Control'] == 'no-store'
      assert (await result.json()) == document(c.stats)
      for source in ["profile", "restore", "undo", "intro"]:
        resp = await client.post(
          "/api/param_set", headers=headers, json={"name": "CarrotResearchMode", "source": source, "value": 1}
        )
        assert resp.status == 403

      def withdraw(root):
        flags["CarrotResearchMode"] = False
        return document(c.stats)

      monkeypatch.setattr(steering_summary, "export_summary", withdraw)
      assert (await request()).status == 403

  asyncio.run(exercise())


def test_consent_requires_local_web_action(monkeypatch):
  routes = load_routes("params")
  app = web.Application()
  routes.register(app)
  writes = []
  monkeypatch.setattr(routes, 'set_param_value', lambda k, v, p: writes.append((k, v)))
  monkeypatch.setattr(routes, 'append_param_change', lambda *a, **kw: None)
  monkeypatch.setattr(routes, 'get_settings_cached', lambda: (None, None, {}, None))

  async def exercise():
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url("/")).rstrip("/")
      body = {"name": "CarrotResearchMode", "value": 1, "source": "web_ui"}
      for headers in [{}, {"Origin": "https://example.com"}, {"Origin": origin, "Forwarded": "for=10.0.0.2"}]:
        assert (await client.post("/api/param_set", headers=headers, json=body)).status == 403
      assert not writes
      assert (await client.post("/api/param_set", headers={"Origin": origin}, json=body)).status == 200
      assert writes == [("CarrotResearchMode", 1)]
      assert (await client.post("/api/param_set", json={**body, "value": 0})).status == 200
      assert writes[-1] == ("CarrotResearchMode", 0)

  asyncio.run(exercise())
