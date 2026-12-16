import asyncio
import socket
import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "tools"))


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@pytest.fixture(scope="session")
def broker_port():
    """A local MQTT broker (amqtt) for end-to-end tests."""
    amqtt_broker = pytest.importorskip("amqtt.broker")
    port = free_port()
    ready = threading.Event()

    def run():
        async def main():
            cfg = {
                "listeners": {"default": {"type": "tcp", "bind": f"127.0.0.1:{port}"}},
                "plugins": {"amqtt.plugins.authentication.AnonymousAuthPlugin": {"allow_anonymous": True}},
            }
            b = amqtt_broker.Broker(cfg)
            await b.start()
            ready.set()
            while True:
                await asyncio.sleep(3600)

        asyncio.run(main())

    threading.Thread(target=run, daemon=True).start()
    assert ready.wait(15), "broker did not start"
    return port
