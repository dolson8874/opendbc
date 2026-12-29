from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from opendbc.car import car_helpers, fw_versions
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_query_definitions import DiagnosticQueryPolicy, FwQueryConfig, Request
from opendbc.car.landrover.diagnostic_query import get_fw_query_policy
from opendbc.car.landrover.values import CAR
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN

DEFENDER = CAR.LANDROVER_DEFENDER_2023
POLICY = get_fw_query_policy(DEFENDER)


@pytest.mark.parametrize("candidate,protected", [(DEFENDER, True), (CAR.RANGEROVER_VOGUE_2017, False),
                                                  (None, False), ("unknown", False), ("TOYOTA_PRIUS", False)])
def test_current_selection_only(monkeypatch, candidate, protected):
  monkeypatch.delenv("FINGERPRINT", raising=False)
  assert (car_helpers.get_fw_query_policy(candidate).obd_multiplexing is False) == protected


def test_explicit_env_selection_precedence(monkeypatch):
  monkeypatch.setenv("FINGERPRINT", DEFENDER)
  assert car_helpers.get_fw_query_policy(None) == POLICY
  assert car_helpers.get_fw_query_policy(CAR.RANGEROVER_VOGUE_2017) == DiagnosticQueryPolicy()


@pytest.mark.parametrize("cached", [False, True])
@pytest.mark.parametrize("skip", [False, True])
def test_fingerprint_protects_port_before_any_query(monkeypatch, cached, skip):
  monkeypatch.delenv("DISABLE_FW_CACHE", raising=False)
  monkeypatch.delenv("FINGERPRINT", raising=False)
  if skip:
    monkeypatch.setenv("SKIP_FW_QUERY", "1")
  else:
    monkeypatch.delenv("SKIP_FW_QUERY", raising=False)
  events = []
  send = Mock()

  def mode(enabled):
    assert enabled is False
    events.append("normal")

  def vin(recv, tx, buses):
    assert events[0] == "normal"
    assert buses == (0,)
    tx([CanData(0x7df, b"vin", 0)])
    events.append("vin")
    return -1, -1, VIN_UNKNOWN

  def present(recv, tx, callback, *, query_policy):
    assert query_policy == POLICY
    callback(False)
    tx([CanData(0x700, b"ecu", 2)])
    events.append("present")
    return set()

  def fw(recv, tx, callback, vin, ecus, *, query_policy):
    assert query_policy == POLICY
    callback(False)
    events.append("fw")
    return []

  monkeypatch.setattr(car_helpers, "get_vin", vin)
  monkeypatch.setattr(car_helpers, "get_present_ecus", present)
  monkeypatch.setattr(car_helpers, "get_fw_versions_ordered", fw)
  monkeypatch.setattr(car_helpers, "match_fw_to_car", lambda *a: (True, set()))
  monkeypatch.setattr(car_helpers, "can_fingerprint", lambda recv: (None, {}))
  cache = SimpleNamespace(brand="landrover", carFw=[1], carVin="SALAA2BK0LH000000") if cached else None
  result = car_helpers.fingerprint(Mock(), send, mode, cache, DEFENDER)
  assert result[0] == DEFENDER
  assert events[0] == events[-1] == "normal"
  assert ("vin" in events) == (not cached and not skip)
  assert all(msg.src != 1 for call in send.call_args_list for msg in call.args[0])


@pytest.mark.parametrize("stage", ["get_vin", "get_present_ecus", "get_fw_versions_ordered"])
def test_query_exception_restores_normal_mode(monkeypatch, stage):
  for key in ("SKIP_FW_QUERY", "DISABLE_FW_CACHE", "FINGERPRINT"):
    monkeypatch.delenv(key, raising=False)
  modes = []
  monkeypatch.setattr(car_helpers, "get_vin", Mock(return_value=(-1, -1, VIN_UNKNOWN)))
  monkeypatch.setattr(car_helpers, "get_present_ecus", Mock(return_value=set()))
  monkeypatch.setattr(car_helpers, "get_fw_versions_ordered", Mock(return_value=[]))
  monkeypatch.setattr(car_helpers, stage, Mock(side_effect=RuntimeError("query failed")))
  with pytest.raises(RuntimeError, match="query failed"):
    car_helpers.fingerprint(Mock(), Mock(), modes.append, None, DEFENDER)
  assert modes and not any(modes)
  assert len(modes) >= 3  # initial confirmation, VIN mode, exception cleanup


def test_unconfirmed_port_stops_before_vin(monkeypatch):
  query = Mock()
  monkeypatch.setattr(car_helpers, "get_vin", query)
  with pytest.raises(TimeoutError):
    car_helpers.fingerprint(Mock(), Mock(), Mock(side_effect=TimeoutError), None, DEFENDER)
  query.assert_not_called()


def test_cached_defender_does_not_protect_unselected_vehicle(monkeypatch):
  monkeypatch.delenv("FINGERPRINT", raising=False)
  monkeypatch.delenv("SKIP_FW_QUERY", raising=False)
  monkeypatch.delenv("DISABLE_FW_CACHE", raising=False)
  monkeypatch.setattr(car_helpers, "can_fingerprint", lambda recv: (None, {}))
  monkeypatch.setattr(car_helpers, "match_fw_to_car", lambda *a: (True, {DEFENDER}))
  modes = []
  cache = SimpleNamespace(brand="landrover", carFw=[1], carVin="SALAA2BK0LH000000")
  car_helpers.fingerprint(Mock(), Mock(), modes.append, cache, None)
  assert modes == [False]  # no early policy inferred from automatic history


def test_send_guard_rejects_entire_batch_and_is_query_local():
  actual_send = Mock()
  guarded = car_helpers.diagnostic_can_send(actual_send, POLICY)
  with pytest.raises(ValueError, match="reserved"):
    guarded([CanData(0x700, b"ok", 0), CanData(0x701, b"blocked", 1)])
  actual_send.assert_not_called()
  guarded([CanData(0x700, b"ok", 0), CanData(0x701, b"ok", 2)])
  assert actual_send.call_count == 1
  actual_send([CanData(0x1f9, b"runtime", 1)])  # original callable is never replaced globally
  assert actual_send.call_count == 2


@pytest.fixture
def requests(monkeypatch):
  ecus = [(CarParams.Ecu.engine, 0x700, None), (CarParams.Ecu.eps, 0x701, 1)]
  reqs = [Request([b"\x22"], [b"\x62"], bus=bus, obd_multiplexing=mode) for bus in (0, 1, 2) for mode in (True, False)]
  config = FwQueryConfig(reqs, b".*", extra_ecus=ecus)
  monkeypatch.setattr(fw_versions, "REQUESTS", [("test", config, r) for r in reqs])
  monkeypatch.setattr(fw_versions, "VERSIONS", {"test": {"car": {e: [b"fw"] for e in ecus}}})
  monkeypatch.setattr(fw_versions, "FW_QUERY_CONFIGS", {"test": config})
  return config


@pytest.mark.parametrize("policy,modes_expected,buses", [(POLICY, [False], {0, 2}),
                                                         (DiagnosticQueryPolicy(), [True, False], {0, 1, 2})])
def test_present_ecus_actual_planner(monkeypatch, requests, policy, modes_expected, buses):
  calls, modes = [], []

  def query(recv, send, addrs, responses, timeout):
    assert {a[2] for a in addrs} <= buses
    assert {a[2] for a in responses} <= buses
    calls.extend(addrs)
    return set()

  monkeypatch.setattr(fw_versions, "get_ecu_addrs", query)
  fw_versions.get_present_ecus(Mock(), Mock(), modes.append, query_policy=policy)
  assert modes == modes_expected
  assert {a[2] for a in calls} == buses
  assert {a[1] for a in calls} == {None, 1}


@pytest.mark.parametrize("ordered", [False, True])
def test_fw_queries_preserve_can0_can2(monkeypatch, requests, ordered):
  calls, modes = [], []

  class Query:
    def __init__(self, send, recv, bus, addrs, *args):
      calls.append(bus)
      self.addrs = addrs

    def get_data(self, timeout):
      return {addr: b"fw" for addr in self.addrs}

  monkeypatch.setattr(fw_versions, "IsoTpParallelQuery", Query)
  if ordered:
    monkeypatch.setattr(fw_versions, "get_brand_ecu_matches", lambda _: {"test": [True]})
    monkeypatch.setattr(fw_versions, "match_fw_to_car", lambda *a, **k: (True, set()))
    result = fw_versions.get_fw_versions_ordered(Mock(), Mock(), modes.append, VIN_UNKNOWN, set(), query_policy=POLICY)
  else:
    result = fw_versions.get_fw_versions(Mock(), Mock(), modes.append, query_brand="test", query_policy=POLICY)
  assert set(calls) == {0, 2}
  assert modes == [False]
  assert {f.bus for f in result} == {0, 2}
  assert not any(f.obdMultiplexing for f in result)


def test_live_port_policy_does_not_force_a_vehicle_identity(monkeypatch):
  for key in ('FINGERPRINT','SKIP_FW_QUERY','DISABLE_FW_CACHE'):
    monkeypatch.delenv(key,raising=False)
  modes=[]
  monkeypatch.setattr(car_helpers,'get_vin',Mock(return_value=(-1,-1,VIN_UNKNOWN)))
  monkeypatch.setattr(car_helpers,'get_present_ecus',Mock(return_value=set()))
  monkeypatch.setattr(car_helpers,'get_fw_versions_ordered',Mock(return_value=[]))
  monkeypatch.setattr(car_helpers,'match_fw_to_car',lambda *a:(True,set()))
  monkeypatch.setattr(car_helpers,'can_fingerprint',lambda recv:(None,{}))
  result=car_helpers.fingerprint(Mock(),Mock(),modes.append,None,None,query_policy=POLICY)
  assert result[0] is None and modes and not any(modes)
  assert car_helpers.get_vin.call_args.args[2]==(0,)
