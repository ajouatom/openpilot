import unittest
import msgq
import concurrent.futures
import multiprocessing
import threading
import time

SERVICE_NAME = 'myService'

def poller():
  context = msgq.Context()

  p = msgq.Poller()

  sub = msgq.SubSocket()
  sub.connect(context, SERVICE_NAME)
  p.registerSocket(sub)

  socks = p.poll(10000)
  r = [s.receive(non_blocking=True) for s in socks]

  return r


def replay_handshake():
  msgq.toggle_fake_events(True)
  handle = msgq.fake_event_handle("inlineReplay", enable=True)
  try:
    p = msgq.Poller()
    pub = msgq.pub_sock("inlineReplay")
    msgq.sub_sock("inlineReplay", poller=p)
    # The socket keeps its replay behavior even if future sockets are ordinary.
    msgq.toggle_fake_events(False)
    pub.send(b"test")

    def release():
      while not handle.recv_called_event.peek():
        time.sleep(0.001)
      handle.recv_ready_event.set()

    worker = threading.Thread(target=release, daemon=True)
    worker.start()
    assert list(p.recv_ready()) == [b"test"]
    worker.join(1)
    assert not worker.is_alive()
  finally:
    msgq.toggle_fake_events(False)


class TestPoller(unittest.TestCase):
  def test_inline_replay_releases_gil(self):
    # Bound a regression that would otherwise hang the Python interpreter.
    child = multiprocessing.get_context("spawn").Process(target=replay_handshake)
    child.start()
    try:
      child.join(10)
      assert child.exitcode == 0
    finally:
      if child.is_alive():
        child.terminate()
        child.join(5)

  def test_recv_ready_order_and_lifetime(self):
    p = msgq.Poller()
    first, last = [msgq.pub_sock(name) for name in ("readyFirst", "readyLast")]
    msgq.sub_sock("readyFirst", poller=p)
    msgq.sub_sock("readyLast", poller=p, conflate=True)
    assert list(p.recv_ready()) == []
    last.send(b"old")
    first.send(b"a")
    first.send(b"b")
    ready = p.recv_ready()
    assert next(ready) == b"a"
    last.send(b"new")
    assert list(ready) == [b"new"]
    last.send(b"last")
    ready = p.recv_ready()
    assert next(ready) == b"b"
    del p
    assert list(ready) == [b"last"]

  def test_recv_ready_consumed_or_abandoned(self):
    p = msgq.Poller()
    first, last = [msgq.pub_sock(name) for name in ("readFirst", "readLast")]
    msgq.sub_sock("readFirst", poller=p)
    sub = msgq.sub_sock("readLast", poller=p)
    for _ in range(2):
      first.send(b"a")
      last.send(b"b")
      ready = p.recv_ready()
      assert next(ready) == b"a"
      assert sub.receive(non_blocking=True) == b"b"
      assert list(ready) == [None]
    first.send(b"c")
    last.send(b"d")
    assert next(p.recv_ready()) == b"c"
    assert list(p.recv_ready()) == [b"d"]

  def test_poll_once(self):
    context = msgq.Context()

    pub = msgq.PubSocket()
    pub.connect(context, SERVICE_NAME)

    with concurrent.futures.ThreadPoolExecutor() as e:
      poll = e.submit(poller)

      pub.wait_for_readers()

      # Send message
      pub.send(b"a")

      # Wait for poll result
      result = poll.result()

    del pub
    context.term()

    assert result == [b"a"]

  def test_poll_and_create_many_subscribers(self):
    context = msgq.Context()

    pub = msgq.PubSocket()
    pub.connect(context, SERVICE_NAME)

    with concurrent.futures.ThreadPoolExecutor() as e:
      poll = e.submit(poller)

      pub.wait_for_readers()
      c = msgq.Context()
      for _ in range(10):
        msgq.SubSocket().connect(c, SERVICE_NAME)

      # Send message
      pub.send(b"a")

      # Wait for poll result
      result = poll.result()

    del pub
    context.term()

    assert result == [b"a"]

  def test_multiple_publishers_exception(self):
    context = msgq.Context()

    with self.assertRaises(msgq.MultiplePublishersError):
      pub1 = msgq.PubSocket()
      pub1.connect(context, SERVICE_NAME)

      pub2 = msgq.PubSocket()
      pub2.connect(context, SERVICE_NAME)

      pub1.send(b"a")

    del pub1
    del pub2
    context.term()

  def test_multiple_messages(self):
    context = msgq.Context()

    pub = msgq.PubSocket()
    pub.connect(context, SERVICE_NAME)

    sub = msgq.SubSocket()
    sub.connect(context, SERVICE_NAME)

    pub.wait_for_readers()

    for i in range(1, 100):
      pub.send(b'a'*i)

    msg_seen = False
    i = 1
    while True:
      r = sub.receive(non_blocking=True)

      if r is not None:
        assert b'a'*i == r

        msg_seen = True
        i += 1

      if r is None and msg_seen:
        break

    del pub
    del sub
    context.term()

  def test_conflate(self):
    context = msgq.Context()

    pub = msgq.PubSocket()
    pub.connect(context, SERVICE_NAME)

    sub = msgq.SubSocket()
    sub.connect(context, SERVICE_NAME, conflate=True)

    pub.wait_for_readers()
    pub.send(b'a')
    pub.send(b'b')

    assert b'b' == sub.receive()

    del pub
    del sub
    context.term()
