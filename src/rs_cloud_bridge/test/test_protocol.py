import time
from rs_cloud_bridge.protocol import validate, Dedup, Topics


def test_validate():
    assert validate({'id': '1', 'type': 'system.ping'})[0]
    assert not validate({'id': '1', 'type': 'bad'})[0]
    assert not validate({'id': '1', 'type': 'system.ping', 'ts': time.time() - 100, 'ttl': 5})[0]


def test_dedup_topics():
    d = Dedup(2)
    assert not d.seen('a') and d.seen('a')
    assert Topics('robots', 'r1').cmd == 'robots/r1/cmd'
