import json
import re

import pytest

from opendbc.car.landrover.tests.longitudinal_rtl_compare import (
  BudgetCase, budget_cases, envelope_cases, session_status_cases, write_bundle,
)


def test_pair_cases_are_request_only_and_independent_anchors_match():
  cases = envelope_cases()
  assert len({case.name for case in cases}) == len(cases)
  for case, raw in zip(cases[:4], (0xFC18, 0, 1000, 0), strict=True):
    assert case.valid and not case.rejected and case.session_id == 0x12345678 and case.raw_value == raw
  corrupt = [case for case in cases if case.name.startswith('flip_')]
  assert len(corrupt) == 64 and all(not c.valid and c.rejected for c in corrupt)
  assert not any(case.frame.address in (0x1F2, 0x1F3) for case in cases)
  assert all(not c.valid and not c.rejected for c in cases if c.name.startswith('bus_') or c.name == 'foreign_id')


def test_budget_pair_covers_u32_overflow_and_all_gate_combinations():
  assert BudgetCase('overflow', 0xFFFFFFFF, 0xFFFFFFFF, 1).expected() == (False, 0)
  assert BudgetCase('large_valid', 0xFFFFFFFF, 0x80000000, 0).expected() == (True, 0x7FFFFFFF)
  gates = [case for case in budget_cases() if case.name.startswith('gates_')]
  assert len(gates) == 16 and sum(case.expected()[0] for case in gates) == 1


def test_explicit_export_is_deterministic_and_never_overwrites_existing_directory(tmp_path):
  first, second = tmp_path / 'first', tmp_path / 'second'
  counts = write_bundle(first)
  assert counts == write_bundle(second)
  assert counts == (426, 150)
  assert sorted(p.name for p in first.iterdir()) == ['expected.json', 'paired_long_tb.vhd']
  for file in first.iterdir():
    assert file.read_bytes() == (second / file.name).read_bytes()
  doc = json.loads((first / 'expected.json').read_text())
  assert (len(doc['envelopes']), len(doc['budgets'])) == counts
  tb = (first / 'paired_long_tb.vhd').read_text()
  assert 'PAIRED_SUMMARY envelopes=426 budgets=150 failures=0' in tb
  assert '__CASES__' not in tb
  with pytest.raises(FileExistsError):
    write_bundle(first)


def test_generated_namespace_name_preserves_vhdl_time_unit(tmp_path):
  directory = tmp_path / 'bundle'
  assert write_bundle(directory) == (426, 150)
  tb = (directory / 'paired_long_tb.vhd').read_text()
  assert 'signal decoded_namespace, op : std_logic_vector(1 downto 0);' in tb
  assert 'valid, rejected, decoded_namespace, op, seq, sid, val, profile, detail);' in tb
  assert tb.count('assert decoded_namespace =') == 2
  assert 'and decoded_namespace = "00" report "IDLE_ENVELOPE"' in tb
  # Every remaining ns token must name a physical time unit, never a signal.
  ns_lines = [line.strip() for line in tb.splitlines() if re.search(r'\bns\b', line)]
  assert len(ns_lines) == 6
  assert all(re.search(r'\b(?:after|for) [15] ns;', line) for line in ns_lines)


def test_supplemental_cases_keep_structural_and_permission_semantics_separate():
  cases = session_status_cases()
  assert len(cases) == 2204 and len({case.name for case in cases}) == len(cases)
  assert {case.expected_namespace for case in cases if case.valid} == {2, 3}
  assert all(case.expected_namespace == 0 and case.profile_id == 0 and case.detail_raw == 0
             for case in cases if not case.valid)
  flips = [case for case in cases if '_flip_' in case.name]
  assert len(flips) == 128 and all(not case.valid and case.rejected for case in flips)
  assert any(case.valid and case.profile_id == 0 for case in cases)
  assert any(case.valid and case.session_id == 0 and case.expected_namespace == 2 for case in cases)
  assert not any(case.valid and case.session_id == 0 and case.operation != 0 and case.expected_namespace == 2 for case in cases)
  status_details = [case for case in cases if case.name.startswith('status_detail_')]
  assert {case.detail_raw for case in status_details} == set(range(256))


def test_opt_in_namespace_export_preserves_original_cases_and_checks_all_fields(tmp_path):
  default, extended, repeated = (tmp_path / name for name in ('default', 'extended', 'repeated'))
  assert write_bundle(default) == (426, 150)
  assert write_bundle(extended, include_session_status=True) == (2630, 150)
  assert write_bundle(repeated, include_session_status=True) == (2630, 150)
  doc = json.loads((extended / 'expected.json').read_text())
  original = json.loads((default / 'expected.json').read_text())
  assert doc['envelopes'] == original['envelopes'] and doc['budgets'] == original['budgets']
  assert len(doc['supplemental_envelopes']) == 2204
  assert doc['scope'] == 'TEST_ONLY_THREE_ENVELOPES_AND_SCALAR_BUDGET_NO_STATE_OWNER'
  tb = (extended / 'paired_long_tb.vhd').read_text()
  assert 'unsigned(decoded_namespace) = ens' in tb
  assert 'unsigned(profile) = eprofile and unsigned(detail) = edetail' in tb
  assert 'PAIRED_SUMMARY envelopes=2630 budgets=150 failures=0' in tb
  assert len(re.findall(r'^    check_frame\(', tb, re.M)) == 2630
  assert len(re.findall(r'^    check_budget\(', tb, re.M)) == 150
  assert all((extended / name).read_bytes() == (repeated / name).read_bytes()
             for name in ('expected.json', 'paired_long_tb.vhd'))
  with pytest.raises(FileExistsError):
    write_bundle(extended, include_session_status=True)
