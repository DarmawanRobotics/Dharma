"""Service calls with a deadline and chains of them, with fake clients (no ROS)."""

from __future__ import annotations

from types import SimpleNamespace

from dharma_bridge.utils.clients import Chain, Clients, Step


class Future:
    def __init__(self):
        self.value = None
        self.cancelled = False

    def done(self):
        return self.value is not None

    def result(self):
        return self.value

    def cancel(self):
        self.cancelled = True


class Client:
    def __init__(self, ready=True):
        self.ready, self.futures = ready, []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.futures.append(Future())
        return self.futures[-1]


class Node:
    def __init__(self, **ready):
        self.ready, self.clients = ready, {}

    def create_client(self, srv, name):
        self.clients[name] = Client(self.ready.get(name, True))
        return self.clients[name]


def answer(node, name, success=True, message=''):
    node.clients[name].futures[-1].value = SimpleNamespace(success=success, message=message)


def test_call_times_out():
    node = Node()
    call = Clients(node).call(object, 'a', None, 1.0, 0.0)
    assert call.poll(0.5) == (False, None)
    assert call.poll(1.0) == (True, None)
    assert node.clients['a'].futures[0].cancelled


def test_unavailable_service():
    assert Clients(Node(a=False)).call(object, 'a', None, 1.0, 0.0) is None


def test_chain_runs_steps_in_order():
    node = Node()
    chain = Chain(Clients(node), [Step(object, 'a', None, False), Step(object, 'b', None)], 1, 0)
    assert 'b' not in node.clients and chain.poll(0.1) is None
    answer(node, 'a', False)  # an optional step may fail
    assert chain.poll(0.2) is None and 'b' in node.clients
    answer(node, 'b', True, 'mode remote')
    ok, message, _ = chain.poll(0.3)
    assert (ok, message) == (True, 'mode remote')


def test_optional_step_skipped_when_unavailable():
    node = Node(a=False)
    chain = Chain(Clients(node), [Step(object, 'a', None, False), Step(object, 'b', None)], 1, 0)
    answer(node, 'b')
    assert chain.poll(0.1)[0] is True


def test_required_step_failures():
    node = Node(b=False)
    assert Chain(Clients(node), [Step(object, 'b', None)], 1, 0).poll(0.0)[:2] == (
        False,
        'b is not available',
    )
    node = Node()
    chain = Chain(Clients(node), [Step(object, 'c', None)], 1, 0)
    assert chain.poll(1.0)[:2] == (False, 'c did not answer')
    chain = Chain(Clients(node), [Step(object, 'd', None)], 1, 0)
    answer(node, 'd', False, 'refused')
    assert chain.poll(0.1)[:2] == (False, 'refused')
    chain = Chain(Clients(node), [Step(object, 'e', None)], 1, 0)
    answer(node, 'e', False, '')
    assert chain.poll(0.1)[:2] == (False, 'e failed')


def test_step_with_its_own_judgement():
    node = Node()

    def judge(response):
        return response.value > 1, f'value {response.value}'

    chain = Chain(Clients(node), [Step(object, 'a', None, judge=judge)], 1, 0)
    node.clients['a'].futures[-1].value = SimpleNamespace(value=2)
    assert chain.poll(0.1)[:2] == (True, 'value 2')
    chain = Chain(Clients(node), [Step(object, 'a', None, judge=judge)], 1, 0)
    node.clients['a'].futures[-1].value = SimpleNamespace(value=0)
    assert chain.poll(0.1)[:2] == (False, 'value 0')


def test_chain_tells_whether_a_call_went_out():
    node = Node(a=False)
    assert not Chain(Clients(node), [Step(object, 'a', None)], 1, 0).sent
    optional = Step(object, 'a', None, required=False)
    assert Chain(Clients(node), [optional, Step(object, 'b', None)], 1, 0).sent
