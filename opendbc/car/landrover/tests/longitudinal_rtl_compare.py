"""Explicit opt-in vector exporter for isolated FPGA units; no hardware or transport.

Emit a testbench in a NEW external directory. Compile it with the two immutable
long_*_unit.vhd inputs supplied separately; do not edit the FPGA project/fileset.
The expected values come from the host fixture, not an imitation of the RTL.
The default compares REQUEST and scalar budgets unchanged. Explicit opt-in adds
SESSION/STATUS structural fields, never a state owner or operational permission.
"""
import itertools
import json
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from opendbc.car.landrover.landrovercan import defender_crc
from opendbc.car.landrover.tests.longitudinal_fixture import (
  FIXTURE_BUS, LEASE_NS, PREPARE_NS, REQUEST_BUDGET_NS, AssumedGates, FixtureFrame, Kind, Request,
  RequestCodec, TransitBudget, source_origin,
)
from opendbc.car.landrover.tests.longitudinal_session_fixture import Session, SessionCodec, SessionOpcode
from opendbc.car.landrover.tests.longitudinal_status_fixture import ReportedState, Status, StatusCodec


@dataclass(frozen=True)
class EnvelopeCase:
  name: str
  frame: FixtureFrame
  valid: bool
  rejected: bool
  operation: int = 0
  sequence: int = 0
  session_id: int = 0
  raw_value: int = 0


def envelope_cases() -> list[EnvelopeCase]:
  codec = RequestCodec()
  cases = []

  def add(name: str, frame: FixtureFrame):
    try:
      decoded = codec.unpack(frame)
    except ValueError:
      # Foreign routing is ignored by the RTL; malformed *recognized* frames
      # have rejected_o. Neither result represents session/permission handling.
      recognized = frame.address == codec.message.address and frame.bus == 1
      cases.append(EnvelopeCase(name, frame, False, recognized))
    else:
      value = codec.message.sigs['ACCEL_REQUEST_MPS2'].get_raw_value(frame.data)
      cases.append(EnvelopeCase(name, frame, True, False, int(decoded.kind),
                                decoded.sequence, decoded.session_id, value))

  for index, wire in enumerate(('507856341218fcea', '50785634120000e7',
                                 '5078563412e803cc', '6078563412000031')):
    add(f'independent_{index}', FixtureFrame(codec.message.address, bytes.fromhex(wire)))
  for seq, sid, raw in itertools.product(range(16), (1, 0x12345678, 0xFFFFFFFF), (-32768, -1, 0, 1, 32767)):
    add(f'value_{seq}_{sid}_{raw}', codec.pack(Request(Kind.ACTIVE, seq, sid, raw * 0.001)))
  base = codec.pack(Request(Kind.ACTIVE, 0, 0x12345678, 1))
  for bit in range(64):
    data = bytearray(base.data)
    data[bit // 8] ^= 1 << (bit % 8)
    add(f'flip_{bit}', replace(base, data=bytes(data)))
  for version, kind, sid, value in itertools.product(range(4), range(4), (0, 1), (-0.001, 0, 0.001)):
    values = {'PROTOCOL_VERSION': version, 'REQUEST_KIND': kind, 'REQUEST_SEQ': 15,
              'SESSION_ID': sid, 'ACCEL_REQUEST_MPS2': value, 'FRAME_CRC': 0}
    address, data, bus = codec.packer.make_can_msg(codec.message.name, 1, values)
    values['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = codec.packer.make_can_msg(codec.message.name, bus, values)
    add(f'fields_{version}_{kind}_{sid}_{value}', FixtureFrame(address, data, bus))
  for bus in (0, 2, 255):
    add(f'bus_{bus}', replace(base, bus=bus))
  add('foreign_id', replace(base, address=0x4AA))
  for ide, rtr in ((True, False), (False, True), (True, True)):
    add(f'flags_{int(ide)}_{int(rtr)}', replace(base, extended=ide, rtr=rtr))
  for length in range(16):
    if length != 8:
      add(f'length_{length}', replace(base, data=(base.data + b'\0' * 8)[:length]))
  return cases


@dataclass(frozen=True)
class NamespaceCase(EnvelopeCase):
  expected_namespace: int = 0
  profile_id: int = 0
  detail_raw: int = 0


def session_status_cases() -> list[NamespaceCase]:
  """Structural events only; no supported profile, state owner or acceptance ACK."""
  session_codec, status_codec = SessionCodec(), StatusCodec()
  cases = []

  def add(name: str, codec, frame: FixtureFrame):
    try:
      decoded = codec.unpack(frame)
    except ValueError:
      recognized = frame.bus == FIXTURE_BUS and frame.address == codec.message.address
      cases.append(NamespaceCase(name, frame, False, recognized))
    else:
      if isinstance(decoded, Session):
        namespace, operation, sequence, detail = 2, int(decoded.opcode), decoded.baseline_sequence, 0
      else:
        namespace, operation, sequence = 3, int(decoded.state), decoded.sequence_ref
        detail = decoded.reason_raw | (int(decoded.selected) << 7)
      cases.append(NamespaceCase(name, frame, True, False, operation, sequence,
                                 decoded.session_id, 0, namespace, decoded.profile_id, detail))

  def raw_frame(codec, fields: dict) -> FixtureFrame:
    values = {**fields, 'FRAME_CRC': 0}
    address, data, bus = codec.packer.make_can_msg(codec.message.name, FIXTURE_BUS, values)
    values['FRAME_CRC'] = defender_crc(data[:7])
    address, data, bus = codec.packer.make_can_msg(codec.message.name, bus, values)
    return FixtureFrame(address, data, bus)

  for opcode, seq, sid, profile in itertools.product(SessionOpcode, range(16), (0, 1, 0xFFFFFFFF), (0, 0xFE, 255)):
    fields = {'PROTOCOL_VERSION': 1, 'SESSION_OPCODE': int(opcode), 'BASELINE_SEQ': seq,
              'SESSION_ID': sid, 'REQUESTED_PROFILE_ID': profile, 'RESERVED_ZERO': 0}
    add(f'session_value_{int(opcode)}_{seq}_{sid}_{profile}', session_codec, raw_frame(session_codec, fields))
  for version, opcode, reserved, sid in itertools.product(range(4), range(4), (0, 1, 128, 255), (0, 1)):
    fields = {'PROTOCOL_VERSION': version, 'SESSION_OPCODE': opcode, 'BASELINE_SEQ': 15,
              'SESSION_ID': sid, 'REQUESTED_PROFILE_ID': 0xFE, 'RESERVED_ZERO': reserved}
    add(f'session_fields_{version}_{opcode}_{reserved}_{sid}', session_codec, raw_frame(session_codec, fields))
  for state, seq, sid, profile, selected in itertools.product(ReportedState, range(16), (0, 1, 0xFFFFFFFF),
                                                             (0, 0xFE, 255), (False, True)):
    frame = status_codec.pack(Status(state, seq, sid, profile, selected, 0))
    add(f'status_value_{int(state)}_{seq}_{sid}_{profile}_{int(selected)}', status_codec, frame)
  for selected, reason in itertools.product((False, True), range(128)):
    frame = status_codec.pack(Status(ReportedState.PERMITTED, 7, 0x12345678, 0xFE, selected, reason))
    add(f'status_detail_{int(selected)}_{reason}', status_codec, frame)
  for version, state, sid, profile in itertools.product(range(4), range(4), (0, 1), (0, 0xFE)):
    fields = {'PROTOCOL_VERSION': version, 'STATUS_STATE': state, 'SESSION_SEQ_REF': 15,
              'SESSION_ID': sid, 'SUPPORTED_PROFILE_ID': profile, 'STATUS_REASON_RAW': 127, 'EXTERNAL_SELECTED': 1}
    add(f'status_fields_{version}_{state}_{sid}_{profile}', status_codec, raw_frame(status_codec, fields))
  bases = ((session_codec, session_codec.pack(Session(SessionOpcode.OPEN, 0, 0x12345678, 0xFE)), 'session'),
           (status_codec, status_codec.pack(Status(ReportedState.READY, 0, 0x12345678, 0xFE)), 'status'))
  for codec, base, prefix in bases:
    for bit in range(64):
      data = bytearray(base.data)
      data[bit // 8] ^= 1 << (bit % 8)
      add(f'{prefix}_flip_{bit}', codec, replace(base, data=bytes(data)))
    for bus in (0, 2, 255):
      add(f'{prefix}_bus_{bus}', codec, replace(base, bus=bus))
    add(f'{prefix}_foreign_id', codec, replace(base, address=0x4AA))
    for ide, rtr in ((True, False), (False, True), (True, True)):
      add(f'{prefix}_flags_{int(ide)}_{int(rtr)}', codec, replace(base, extended=ide, rtr=rtr))
    for length in range(16):
      if length != 8:
        add(f'{prefix}_length_{length}', codec, replace(base, data=(base.data + bytes(8))[:length]))
  return cases


@dataclass(frozen=True)
class BudgetCase:
  name: str
  budget: int
  elapsed: int
  handoff_bound: int
  metadata: bool = True
  generation: bool = True
  barrier: bool = True
  profile: bool = True

  def expected(self) -> tuple[bool, int]:
    if not AssumedGates(self.barrier, self.profile, True).valid:
      return False, 0
    origin = source_origin(Request(Kind.ACTIVE, 1, 1, 0), domain='host', epoch=1, generated_ns=0)
    value = TransitBudget(self.budget, 'host', 1, 0, 1, origin)
    try:
      result = value.handoff(now_ns=self.elapsed, domain='host', epoch=1,
                             generation=1 if self.generation else 2,
                             transfer_bound_ns=self.handoff_bound if self.metadata else None,
                             next_domain='fpga', next_epoch=3, next_entry_ns=7)
    except ValueError:
      return False, 0
    return True, result.remaining_ns


def budget_cases() -> list[BudgetCase]:
  cases = []
  for budget in (REQUEST_BUDGET_NS, LEASE_NS, PREPARE_NS):
    for delta in (-1, 0, 1):
      cases.append(BudgetCase(f'boundary_{budget}_{delta}', budget, budget - 10 + delta, 10))
  for index, (budget, elapsed, handoff) in enumerate(itertools.product((0, 1, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFF), repeat=3)):
    cases.append(BudgetCase(f'u32_{index}', budget, elapsed, handoff))
  for index, gates in enumerate(itertools.product((False, True), repeat=4)):
    cases.append(BudgetCase(f'gates_{index}', 100, 10, 20, *gates))
  return cases


def write_bundle(directory: Path, *, include_session_status: bool = False) -> tuple[int, int]:
  # No implicit source checkout, compiler execution, network or device access.
  directory.mkdir(parents=True, exist_ok=False)
  envelopes, budgets = envelope_cases(), budget_cases()
  supplemental = session_status_cases() if include_session_status else []
  calls = []
  for case in envelopes:
    data = (case.frame.data + bytes(8))[:8].hex()
    calls.append(f'    check_frame("{case.name}", x"{data}", {case.frame.bus}, {case.frame.address}, '
                 f'{len(case.frame.data)}, \'{int(case.frame.extended)}\', \'{int(case.frame.rtr)}\', '
                 f'\'{int(case.valid)}\', \'{int(case.rejected)}\', {case.operation}, {case.sequence}, '
                 f'x"{case.session_id:08x}", x"{case.raw_value:04x}");')
  for case in supplemental:
    data = (case.frame.data + bytes(8))[:8].hex()
    calls.append(f'    check_frame("{case.name}", x"{data}", {case.frame.bus}, {case.frame.address}, '
                 f'{len(case.frame.data)}, \'{int(case.frame.extended)}\', \'{int(case.frame.rtr)}\', '
                 f'\'{int(case.valid)}\', \'{int(case.rejected)}\', {case.operation}, {case.sequence}, '
                 f'x"{case.session_id:08x}", x"{case.raw_value:04x}", '
                 f'{case.expected_namespace}, {case.profile_id}, {case.detail_raw});')
  for case in budgets:
    ok, remaining = case.expected()
    flags = ', '.join(f"'{int(v)}'" for v in (case.metadata, case.generation, case.barrier, case.profile))
    calls.append(f'    check_budget("{case.name}", x"{case.budget:08x}", x"{case.elapsed:08x}", '
                 f'x"{case.handoff_bound:08x}", {flags}, \'{int(ok)}\', x"{remaining:08x}");')
  manifest = {'scope': 'TEST_ONLY_REQUEST_AND_SCALAR_BUDGET',
              'envelopes': [{**asdict(case), 'frame': {**asdict(case.frame), 'data': case.frame.data.hex()}} for case in envelopes],
              'budgets': [{**asdict(case), 'expected': case.expected()} for case in budgets]}
  if include_session_status:
    manifest['scope'] = 'TEST_ONLY_THREE_ENVELOPES_AND_SCALAR_BUDGET_NO_STATE_OWNER'
    manifest['supplemental_envelopes'] = [
      {**asdict(case), 'frame': {**asdict(case.frame), 'data': case.frame.data.hex()}} for case in supplemental]
  (directory / 'expected.json').write_text(json.dumps(manifest, indent=2) + '\n')
  template = '''library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity paired_long_tb is end;
architecture test of paired_long_tb is
  signal clk : std_logic := '0';
  signal rst : std_logic := '1';
  signal frame_valid, sample_valid, ide, rtr : std_logic := '0';
  signal bus_i : std_logic_vector(7 downto 0) := (others => '0');
  signal id_i : std_logic_vector(10 downto 0) := (others => '0');
  signal dlc : std_logic_vector(3 downto 0) := x"8";
  signal data : std_logic_vector(63 downto 0) := (others => '0');
  signal valid, rejected, budget_ok : std_logic;
  signal decoded_namespace, op : std_logic_vector(1 downto 0);
  signal seq : std_logic_vector(3 downto 0);
  signal sid, remaining : std_logic_vector(31 downto 0);
  signal val : std_logic_vector(15 downto 0);
  signal profile, detail : std_logic_vector(7 downto 0);
  signal metadata, generation, barrier, profile_valid : std_logic := '0';
  signal budget, elapsed, handoff_bound : std_logic_vector(31 downto 0) := (others => '0');
begin
  clk <= not clk after 5 ns;
  decoder : entity work.long_envelope_unit generic map(497, 498, 499)
    port map(clk, rst, frame_valid, bus_i, ide, rtr, id_i, dlc, data,
             valid, rejected, decoded_namespace, op, seq, sid, val, profile, detail);
  age_unit : entity work.long_budget_unit
    port map(clk, rst, sample_valid, metadata, generation, barrier, profile_valid,
             budget, elapsed, handoff_bound, budget_ok, remaining);
  process
    procedure check_frame(label_s : string; d : std_logic_vector(63 downto 0);
      b, address, length : natural; ext, remote_f, ev, er : std_logic;
      eop, eseq : natural; esid : std_logic_vector(31 downto 0); eval : std_logic_vector(15 downto 0)) is
    begin
      wait until falling_edge(clk);
      frame_valid <= '1'; data <= d; bus_i <= std_logic_vector(to_unsigned(b, 8));
      id_i <= std_logic_vector(to_unsigned(address, 11)); dlc <= std_logic_vector(to_unsigned(length, 4));
      ide <= ext; rtr <= remote_f;
      wait until rising_edge(clk); wait for 1 ns;
      assert valid = ev and rejected = er report "ENVELOPE_RESULT " & label_s severity failure;
      if ev = '1' then
        assert decoded_namespace = "01" and unsigned(op) = eop and unsigned(seq) = eseq and sid = esid and val = eval
          and profile = x"00" and detail = x"00" report "ENVELOPE_FIELDS " & label_s severity failure;
      else
        assert decoded_namespace = "00" and op = "00" and seq = x"0" and sid = x"00000000" and val = x"0000"
          and profile = x"00" and detail = x"00" report "NO_OLD_FIELDS " & label_s severity failure;
      end if;
    end;
    procedure check_budget(label_s : string; b, e, h : std_logic_vector(31 downto 0);
      m, g, bar, p, expected_ok : std_logic; expected_remaining : std_logic_vector(31 downto 0)) is
    begin
      wait until falling_edge(clk);
      frame_valid <= '0'; sample_valid <= '1'; budget <= b; elapsed <= e; handoff_bound <= h;
      metadata <= m; generation <= g; barrier <= bar; profile_valid <= p;
      wait until rising_edge(clk); wait for 1 ns;
      assert budget_ok = expected_ok and remaining = expected_remaining report "BUDGET_RESULT " & label_s severity failure;
      assert valid = '0' and rejected = '0' and decoded_namespace = "00" report "IDLE_ENVELOPE" severity failure;
    end;
  begin
    wait for 1 ns;
    assert valid = '0' and rejected = '0' and budget_ok = '0' and remaining = x"00000000"
      report "RESET_OUTPUTS" severity failure;
    wait until falling_edge(clk); rst <= '0';
__CASES__
    wait until falling_edge(clk); frame_valid <= '0'; sample_valid <= '0';
    wait until rising_edge(clk); wait for 1 ns;
    assert valid = '0' and rejected = '0' and budget_ok = '0' and remaining = x"00000000"
      report "IDLE_OUTPUTS" severity failure;
    rst <= '1'; wait for 1 ns;
    assert valid = '0' and rejected = '0' and budget_ok = '0' report "FINAL_RESET" severity failure;
    report "PAIRED_SUMMARY envelopes=__ENVELOPES__ budgets=__BUDGETS__ failures=0" severity note;
    std.env.stop;
    wait;
  end process;
end;
'''
  if include_session_status:
    # Parameterize the existing bench instead of duplicating its clock/check loop.
    template = template.replace('eval : std_logic_vector(15 downto 0)) is',
                                'eval : std_logic_vector(15 downto 0); ens : natural := 1; '
                                'eprofile, edetail : natural := 0) is')
    template = template.replace('decoded_namespace = "01"', 'unsigned(decoded_namespace) = ens')
    template = template.replace('and profile = x"00" and detail = x"00" report "ENVELOPE_FIELDS ',
                                'and unsigned(profile) = eprofile and unsigned(detail) = edetail report "ENVELOPE_FIELDS ')
  count = len(envelopes) + len(supplemental)
  source = template.replace('__CASES__', '\n'.join(calls)).replace('__ENVELOPES__', str(count))
  (directory / 'paired_long_tb.vhd').write_text(source.replace('__BUDGETS__', str(len(budgets))))
  return count, len(budgets)
