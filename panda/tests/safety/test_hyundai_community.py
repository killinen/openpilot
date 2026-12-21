#!/usr/bin/env python3
import unittest
from dataclasses import dataclass
from typing import cast

from panda import Panda
from panda.tests.libpanda import libpanda_py
import panda.tests.safety.common as common


def _crc8_pedal(data: bytes) -> int:
  crc = 0xFF
  poly = 0xD5
  for i in range(len(data) - 1, -1, -1):
    crc ^= data[i]
    for _ in range(8):
      if crc & 0x80:
        crc = ((crc << 1) ^ poly) & 0xFF
      else:
        crc = (crc << 1) & 0xFF
  return crc


def _crc8_trqi(addr: int, data: bytes) -> int:
  crc = 0
  for byte in ((addr & 0xFF), ((addr >> 8) & 0xFF), *data):
    crc ^= byte
    for _ in range(8):
      if crc & 0x80:
        crc = ((crc << 1) ^ 0x07) & 0xFF
      else:
        crc = (crc << 1) & 0xFF
  return crc


def _i30_compute_checksum(addr: int, dat: bytes) -> int:
  if addr in (0x165, 0x2B0):
    data_length = 5 if addr == 0x2B0 else 7
    chksum = 0
    for i in range(data_length):
      b = dat[i]
      if addr == 0x2B0 and i == 4:
        b &= 0x0F
      chksum ^= b
    if addr == 0x2B0:
      chksum = ((chksum & 0x0F) ^ (chksum >> 4)) & 0xFF
    return chksum

  if addr in (0x200, 0x201):
    return _crc8_pedal(dat[:5])

  if addr in (0x231, 0x232):
    return _crc8_trqi(addr, dat[:6])

  if addr == 0x22F:
    ssc_chksum = 0x22F
    for i in range(1, 7):
      ssc_chksum += dat[i]
    ssc_chksum = ((ssc_chksum & 0xFF) + (ssc_chksum >> 8)) & 0xFFFF
    return ssc_chksum & 0xFF

  chksum = 0
  for i in range(8):
    b = dat[i]
    if addr == 0x260 and i == 7:
      b &= 0xF0
    if addr == 0x081 and i == 7:
      b &= 0x0F
    chksum += (b % 16) + (b // 16)
  return (16 - (chksum % 16)) % 16


def _trqi_driver_ncm(raw_diff: int) -> int:
  """Panda's 0x243 decode: SNR1-SNR2 counts (1.25 mV) to driver Ncm, truncated like C."""
  n = raw_diff * 125 + 9500
  q = abs(n) // 342
  return q if n >= 0 else -q


def _trqi_raw_diff_for(driver_ncm: int) -> int:
  return next(d for d in range(-4000, 4001) if _trqi_driver_ncm(d) == driver_ncm)


@dataclass
class _I30Counters:
  # Default all counters to 0 so the first sent counter=1 is "correct" (expected last+1).
  c081: int = 0
  c165: int = 0
  c22f: int = 0
  c241: int = 0
  c243: int = 0
  c201: int = 0
  c231: int = 0
  c232: int = 0
  c260: int = 0
  c2b0: int = 0
  c200: int = 0


class _I30MsgFactory:
  def __init__(self):
    self.c = _I30Counters()

  def _next(self, name: str, max_counter: int) -> int:
    current = cast(int, getattr(self.c, name))
    v = (current + 1) % (max_counter + 1)
    setattr(self.c, name, v)
    return v

  def msg_081(self, brake_pressed: bool) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    if brake_pressed:
      dat[0] |= 0x80
    cnt = self._next("c081", 15)
    dat[7] = cnt & 0x0F  # low nibble
    chksum = _i30_compute_checksum(0x081, bytes(dat))
    dat[7] = (chksum << 4) | (dat[7] & 0x0F)
    return common.make_msg(0, 0x081, 8, bytes(dat))

  def msg_329(self, brake_act: int) -> libpanda_py.CANPacket:
    return common.make_msg(0, 0x329, 8, bytes((0, 0, 0, 0, brake_act, 0, 0, 0)))

  def msg_165(self) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    cnt = self._next("c165", 15)
    dat[6] = cnt & 0x0F
    dat[7] = _i30_compute_checksum(0x165, bytes(dat)) & 0xFF
    return common.make_msg(0, 0x165, 8, bytes(dat))

  def msg_2b0(self) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 5)
    cnt = self._next("c2b0", 15)
    dat[4] = cnt & 0x0F
    chksum = _i30_compute_checksum(0x2B0, bytes(dat))
    dat[4] = ((chksum & 0x0F) << 4) | (dat[4] & 0x0F)
    return common.make_msg(0, 0x2B0, 5, bytes(dat))

  def msg_22f(self, bus: int = 1) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    cnt = self._next("c22f", 15)
    dat[1] = (dat[1] & 0xF0) | (cnt & 0x0F)
    dat[0] = _i30_compute_checksum(0x22F, bytes(dat)) & 0xFF
    return common.make_msg(bus, 0x22F, 8, bytes(dat))

  def msg_241(self, corrupt_crc: bool = False, counter: int | None = None) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    cnt = self._next("c241", 15) if counter is None else counter
    dat[5] = ((cnt & 0x0F) << 4) | 0x0B
    dat[6] = 0xA5
    dat[7] = _crc8_trqi(0x241, dat[:7]) ^ (0xFF if corrupt_crc else 0)
    return common.make_msg(1, 0x241, 8, bytes(dat))

  def msg_243(self, driver_ncm: int = 0, corrupt_crc: bool = False, counter: int | None = None) -> libpanda_py.CANPacket:
    diff = _trqi_raw_diff_for(driver_ncm)
    snr1, snr2 = 2000 + (diff - diff // 2), 2000 - diff // 2
    packed = snr1 | (snr2 << 12) | (2000 << 24) | (2000 << 36)
    dat = bytearray(packed.to_bytes(6, "little") + b"\x00\x00")
    dat[6] = self._next("c243", 255) if counter is None else counter
    dat[7] = _crc8_trqi(0x243, dat[:7]) ^ (0xFF if corrupt_crc else 0)
    return common.make_msg(1, 0x243, 8, bytes(dat))

  def msg_1f1(self, moving: bool) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    # i30 uses (speed_fl + speed_rr) * 2 > 30 to determine moving.
    speed = 20 if moving else 0
    speed_fl = speed
    speed_rr = speed
    dat[2] = speed_fl & 0xFF
    dat[3] = (speed_fl >> 8) & 0x0F
    dat[6] = (speed_rr << 4) & 0xF0
    dat[7] = (speed_rr >> 4) & 0xFF
    return common.make_msg(0, 0x1F1, 8, bytes(dat))

  def msg_260(self, cruise_engaged: bool, cruise_main: bool, gas_pressed: bool) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    if cruise_engaged:
      dat[3] |= 1 << 2
    if cruise_main:
      dat[3] |= 1 << 1

    # Counter lives in bits 4-5 of byte 7, gas pressed in bit 6.
    cnt = self._next("c260", 3) & 0x3
    upper = (cnt << 4) & 0x30
    if gas_pressed:
      upper |= 0x40
    dat[7] = upper

    chksum = _i30_compute_checksum(0x260, bytes(dat))
    dat[7] = (dat[7] & 0xF0) | (chksum & 0x0F)
    return common.make_msg(0, 0x260, 8, bytes(dat))

  def msg_201(self, interceptor_raw: int, bus: int = 1) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 6)
    dat[0] = (interceptor_raw >> 8) & 0xFF
    dat[1] = interceptor_raw & 0xFF
    dat[2] = (interceptor_raw >> 8) & 0xFF
    dat[3] = interceptor_raw & 0xFF
    cnt = self._next("c201", 15)
    dat[4] = cnt & 0x0F
    dat[5] = _i30_compute_checksum(0x201, bytes(dat)) & 0xFF
    return common.make_msg(bus, 0x201, 6, bytes(dat))

  def msg_4f0(self, button: int, main_button: bool = False) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 8)
    dat[0] = button & 0x7
    if main_button:
      dat[3] |= 1 << 0
    return common.make_msg(0, 0x4F0, 8, bytes(dat))

  def msg_200_gas_cmd(self, enable: bool, gas_command: int, gas_command2: int, counter: int | None = None) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 6)
    dat[0] = (gas_command >> 8) & 0xFF
    dat[1] = gas_command & 0xFF
    dat[2] = (gas_command2 >> 8) & 0xFF
    dat[3] = gas_command2 & 0xFF

    if counter is None:
      counter = self._next("c200", 15)

    dat[4] = (counter & 0x0F) | (0x80 if enable else 0x00)
    dat[5] = _i30_compute_checksum(0x200, bytes(dat)) & 0xFF
    return common.make_msg(1, 0x200, 6, bytes(dat))

  def msg_231_trqi(self, delta: int, rel: bool, rele: bool, counter: int | None = None, delta_redundant: int | None = None) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 7)
    if delta_redundant is None:
      delta_redundant = delta
    if counter is None:
      counter = self._next("c231", 15)

    delta_raw = delta & 0xFFFF
    delta_redundant_raw = delta_redundant & 0xFFFF
    dat[0] = delta_raw & 0xFF
    dat[1] = (delta_raw >> 8) & 0xFF
    dat[2] = delta_redundant_raw & 0xFF
    dat[3] = (delta_redundant_raw >> 8) & 0xFF
    dat[4] = (0x01 if rel else 0x00) | (0x02 if rele else 0x00)
    dat[5] = counter & 0x0F
    dat[6] = _i30_compute_checksum(0x231, bytes(dat)) & 0xFF
    return common.make_msg(1, 0x231, 7, bytes(dat))

  def msg_232_trqi(self, torque: int, rel: bool, rele: bool, counter: int | None = None,
                   torque_complement_raw: int | None = None) -> libpanda_py.CANPacket:
    dat = bytearray(b"\x00" * 7)
    if counter is None:
      counter = self._next("c232", 15)

    torque_raw = torque & 0x0FFF
    if torque_complement_raw is None:
      torque_complement_raw = torque_raw ^ 0x0FFF

    dat[0] = torque_raw & 0xFF
    dat[1] = (torque_raw >> 8) & 0x0F
    dat[2] = torque_complement_raw & 0xFF
    dat[3] = (torque_complement_raw >> 8) & 0x0F
    dat[4] = (0x01 if rel else 0x00) | (0x02 if rele else 0x00)
    dat[5] = counter & 0x0F
    dat[6] = _i30_compute_checksum(0x232, bytes(dat)) & 0xFF
    return common.make_msg(1, 0x232, 7, bytes(dat))


def _ramp_trqi(test, target: int, step: int = 16, neutral_first: bool = True) -> int:
  """Neutral, then 0x232 steps of at most `step` Ncm every 10 ms. Returns the next counter."""
  if neutral_first:
    test.assertTrue(test._tx(test.packer.msg_232_trqi(torque=0, rel=False, rele=False, counter=0)))
  test.safety.set_controls_allowed(1)
  torque, counter, timer = 0, 1, 1000000
  while torque != target:
    torque = min(torque + step, target) if target > torque else max(torque - step, target)
    timer += 10000
    test.safety.set_timer(timer)
    test.assertTrue(test._tx(test.packer.msg_232_trqi(torque=torque, rel=True, rele=True, counter=counter & 0x0F)), torque)
    counter += 1
  return counter & 0x0F


class _I30TrqiTorqueLimitTests:
  """Panda limits 0x232 against the driver and in rate, like other torque-sensor cars."""

  def _driver(self, ncm: int, frames: int = 6):
    for _ in range(frames):
      self.assertTrue(self._rx(self.packer.msg_243(ncm)))

  def _step(self, torque: int, counter: int) -> bool:
    return self._tx(self.packer.msg_232_trqi(torque=torque, rel=True, rele=True, counter=counter & 0x0F))

  def test_trqi_rate_up_limit(self):
    for sign in (1, -1):
      for step, allowed in ((16, True), (17, False)):
        with self.subTest(sign=sign, step=step):
          self.setUp()
          counter = _ramp_trqi(self, sign * 400)
          self.assertEqual(self._step(sign * (400 + step), counter), allowed)

  def test_trqi_unwind_is_not_rate_limited(self):
    counter = _ramp_trqi(self, 800)
    self.assertTrue(self._step(0, counter))
    self.assertTrue(self._step(-16, counter + 1))

  def test_trqi_real_time_rate_limit(self):
    self.assertTrue(self._tx(self.packer.msg_232_trqi(torque=0, rel=False, rele=False, counter=0)))
    self.safety.set_controls_allowed(1)
    self.safety.set_timer(1000000)
    # The window starts at the first active frame, 16 Ncm: 448 Ncm more is allowed.
    for i in range(1, 30):
      self.assertTrue(self._step(16 * i, i), i)
    self.assertFalse(self._step(16 * 30, 30))

  def test_trqi_driver_opposing_limits_torque(self):
    counter = _ramp_trqi(self, 800)
    self._driver(-300)  # limit 1201 + (100 - 300) * 2 = 801
    self.assertTrue(self._step(800, counter))
    self._driver(-500)  # limit 401: above it, fall at least 30 Ncm per frame
    self.assertFalse(self._step(771, counter + 1))

  def test_trqi_driver_opposing_command_falls_at_rate_down(self):
    counter = _ramp_trqi(self, 800)
    self._driver(-500)
    torque = 800
    while torque > 401:
      torque = max(torque - 30, 401)
      self.assertTrue(self._step(torque, counter), torque)
      counter += 1
    self.assertFalse(self._step(torque + 1, counter))

  def test_trqi_driver_opposing_negative_command(self):
    counter = _ramp_trqi(self, -800)
    self._driver(500)
    self.assertFalse(self._step(-771, counter))
    self.setUp()
    counter = _ramp_trqi(self, -800)
    self._driver(500)
    self.assertTrue(self._step(-770, counter))

  def test_trqi_driver_assisting_or_light_is_free(self):
    for driver in (500, -100, 0):
      with self.subTest(driver=driver):
        self.setUp()
        self._driver(driver)
        counter = _ramp_trqi(self, 1200)
        self.assertTrue(self._step(1201, counter))

  def test_trqi_driver_torque_needs_a_valid_0x243(self):
    counter = _ramp_trqi(self, 800)
    for _ in range(6):
      self.assertFalse(self._rx(self.packer.msg_243(-1000, corrupt_crc=True)))
    # A bad frame revokes controls; it must not count as driver torque either.
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._step(800, counter))

  def test_trqi_driver_torque_decode(self):
    self.assertEqual(_trqi_driver_ncm(-76), 0)   # SNR1-SNR2 = -95 mV at rest
    self.assertEqual(_trqi_driver_ncm(-76 + 274), 100)  # +342 mV is 1 Nm
    self.assertEqual(_trqi_driver_ncm(-76 - 274), -100)


class TestHyundaiCommunityI30Lateral(_I30TrqiTorqueLimitTests, common.PandaSafetyTestBase):
  TX_MSGS = [(0x232, 1, 7)]

  def setUp(self):
    self.packer = _I30MsgFactory()
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(Panda.SAFETY_HYUNDAI_COMMUNITY, Panda.FLAG_I30_TRQI)
    self.safety.init_tests()

  def test_cruise_engage_controls_allowed(self):
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=True, cruise_main=False, gas_pressed=False)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=False, cruise_main=False, gas_pressed=False)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_gas_pressed_disables_controls(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=True, cruise_main=False, gas_pressed=False)))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=True, cruise_main=False, gas_pressed=True)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_rx_checks_cover_all_checksum_modes(self):
    self.assertTrue(self._rx(self.packer.msg_081(brake_pressed=False)))
    self.assertTrue(self._rx(self.packer.msg_165()))
    self.assertTrue(self._rx(self.packer.msg_2b0()))
    self.assertTrue(self._rx(self.packer.msg_1f1(moving=False)))
    self.assertTrue(self._rx(self.packer.msg_1f1(moving=True)))
    self.assertTrue(self._rx(self.packer.msg_241()))

  def test_gas_command_blocked_in_lateral_mode(self):
    msg = self.packer.msg_200_gas_cmd(enable=False, gas_command=0, gas_command2=0)
    self.assertFalse(self._tx(msg))

  def test_unsupported_delta_command_blocked(self):
    self.assertFalse(self._tx(self.packer.msg_231_trqi(delta=0, rel=False, rele=False, counter=0)))

  def test_trqi_torque_authority_boundary(self):
    for torque, allowed in [(-1202, False), (-1201, True), (-1200, True),
                            (1200, True), (1201, True), (1202, False)]:
      with self.subTest(torque=torque):
        self.setUp()
        counter = _ramp_trqi(self, 1200 if torque > 0 else -1200)
        self.assertEqual(self._tx(self.packer.msg_232_trqi(torque=torque, rel=True, rele=True, counter=counter)), allowed)

  def test_trqi_torque_counter_crc_and_controls(self):
    neutral = self.packer.msg_232_trqi(torque=0, rel=False, rele=False, counter=0)
    self.assertTrue(self._tx(neutral))

    counter = _ramp_trqi(self, 400, neutral_first=False)
    nxt = counter & 0x0F

    bad_counter = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=(counter + 2) & 0x0F)
    self.assertFalse(self._tx(bad_counter))

    bad_complement = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt, torque_complement_raw=(400 & 0x0FFF))
    self.assertFalse(self._tx(bad_complement))

    dat = bytearray(self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt).data)
    dat[6] ^= 0xFF
    bad_crc = common.make_msg(1, 0x232, 7, bytes(dat))
    self.assertFalse(self._tx(bad_crc))

    too_large = self.packer.msg_232_trqi(torque=1202, rel=True, rele=True, counter=nxt)
    self.assertFalse(self._tx(too_large))

    self.safety.set_controls_allowed(0)
    blocked_no_controls = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt)
    self.assertFalse(self._tx(blocked_no_controls))


class TestHyundaiCommunityI30Longitudinal(_I30TrqiTorqueLimitTests, common.PandaSafetyTestBase):
  TX_MSGS = [(0x200, 1, 6), (0x232, 1, 7)]
  I30_LONGITUDINAL_PARAM = 4

  def setUp(self):
    self.packer = _I30MsgFactory()
    self.safety = libpanda_py.libpanda
    self.safety.set_safety_hooks(Panda.SAFETY_HYUNDAI_COMMUNITY, self.I30_LONGITUDINAL_PARAM | Panda.FLAG_I30_TRQI)
    self.safety.init_tests()

  def test_button_enable_disable(self):
    self.assertTrue(self._rx(self.packer.msg_4f0(button=0, main_button=False)))
    self.assertTrue(self._rx(self.packer.msg_4f0(button=1, main_button=False)))
    self.assertTrue(self._rx(self.packer.msg_4f0(button=0, main_button=False)))
    self.assertTrue(self.safety.get_controls_allowed())

    self.assertTrue(self._rx(self.packer.msg_4f0(button=4, main_button=False)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_stock_cruise_main_disables_controls(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=False, cruise_main=True, gas_pressed=False)))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_gas_interceptor_sets_gas_pressed(self):
    self.safety.set_controls_allowed(1)
    self.assertTrue(self._rx(self.packer.msg_201(interceptor_raw=750)))
    self.assertFalse(self.safety.get_gas_pressed_prev())
    self.assertTrue(self.safety.get_controls_allowed())

    self.safety.set_controls_allowed(1)
    self.assertTrue(self._rx(self.packer.msg_201(interceptor_raw=2000)))
    self.assertTrue(self.safety.get_gas_pressed_prev())
    self.assertFalse(self.safety.get_controls_allowed())

  def test_gas_command_counter_checksum_and_limits(self):
    self.assertTrue(self._rx(self.packer.msg_260(cruise_engaged=False, cruise_main=False, gas_pressed=False)))
    self.assertTrue(self._rx(self.packer.msg_4f0(button=1, main_button=False)))
    self.assertTrue(self._rx(self.packer.msg_4f0(button=0, main_button=False)))
    self.assertTrue(self.safety.get_controls_allowed())

    neutral = self.packer.msg_200_gas_cmd(enable=False, gas_command=0, gas_command2=0, counter=0)
    self.assertTrue(self._tx(neutral))

    enabled = self.packer.msg_200_gas_cmd(enable=True, gas_command=1000, gas_command2=1000, counter=1)
    self.assertTrue(self._tx(enabled))

    bad_gas_command2_range = self.packer.msg_200_gas_cmd(enable=True, gas_command=1000, gas_command2=2000, counter=2)
    self.assertFalse(self._tx(bad_gas_command2_range))

    self.safety.set_controls_allowed(0)
    blocked_no_controls = self.packer.msg_200_gas_cmd(enable=True, gas_command=1000, gas_command2=1000, counter=2)
    self.assertFalse(self._tx(blocked_no_controls))
    self.safety.set_controls_allowed(1)

    bad_counter = self.packer.msg_200_gas_cmd(enable=True, gas_command=1000, gas_command2=1000, counter=4)
    self.assertFalse(self._tx(bad_counter))

    bad_neutral = self.packer.msg_200_gas_cmd(enable=False, gas_command=1, gas_command2=0, counter=2)
    self.assertFalse(self._tx(bad_neutral))

    dat = bytearray(b"\x00" * 6)
    dat[0] = (1000 >> 8) & 0xFF
    dat[1] = 1000 & 0xFF
    dat[2] = (1000 >> 8) & 0xFF
    dat[3] = 1000 & 0xFF
    dat[4] = (2 & 0x0F) | 0x80
    dat[5] = (_i30_compute_checksum(0x200, bytes(dat)) ^ 0xFF) & 0xFF
    bad_crc = common.make_msg(1, 0x200, 6, bytes(dat))
    self.assertFalse(self._tx(bad_crc))

    bad_range = self.packer.msg_200_gas_cmd(enable=True, gas_command=3000, gas_command2=1000, counter=2)
    self.assertFalse(self._tx(bad_range))

  def test_unsupported_delta_command_blocked(self):
    self.assertFalse(self._tx(self.packer.msg_231_trqi(delta=0, rel=False, rele=False, counter=0)))

  def test_trqi_torque_authority_boundary(self):
    for torque, allowed in [(-1202, False), (-1201, True), (-1200, True),
                            (1200, True), (1201, True), (1202, False)]:
      with self.subTest(torque=torque):
        self.setUp()
        counter = _ramp_trqi(self, 1200 if torque > 0 else -1200)
        self.assertEqual(self._tx(self.packer.msg_232_trqi(torque=torque, rel=True, rele=True, counter=counter)), allowed)

  def test_trqi_torque_counter_crc_and_controls(self):
    neutral = self.packer.msg_232_trqi(torque=0, rel=False, rele=False, counter=0)
    self.assertTrue(self._tx(neutral))

    counter = _ramp_trqi(self, 400, neutral_first=False)
    nxt = counter & 0x0F

    bad_counter = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=(counter + 2) & 0x0F)
    self.assertFalse(self._tx(bad_counter))

    bad_complement = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt, torque_complement_raw=(400 & 0x0FFF))
    self.assertFalse(self._tx(bad_complement))

    dat = bytearray(self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt).data)
    dat[6] ^= 0xFF
    bad_crc = common.make_msg(1, 0x232, 7, bytes(dat))
    self.assertFalse(self._tx(bad_crc))

    too_large = self.packer.msg_232_trqi(torque=1202, rel=True, rele=True, counter=nxt)
    self.assertFalse(self._tx(too_large))

    self.safety.set_controls_allowed(0)
    blocked_no_controls = self.packer.msg_232_trqi(torque=400, rel=True, rele=True, counter=nxt)
    self.assertFalse(self._tx(blocked_no_controls))

  def test_fwd_hook_blocks(self):
    for addr in (0x081, 0x165, 0x1F1, 0x329):
      self.assertEqual(self.safety.safety_fwd_hook(0, addr), 1)

    self.assertEqual(self.safety.safety_fwd_hook(0, 0x123), -1)
    self.assertEqual(self.safety.safety_fwd_hook(1, 0x081), -1)


class TestI30BackendSafety(common.PandaSafetyTestBase):
  def _setup_mode(self, trqi: bool, longitudinal: bool):
    self.packer = _I30MsgFactory()
    self.safety = libpanda_py.libpanda
    param = (Panda.FLAG_I30_TRQI if trqi else 0) | (Panda.FLAG_I30_LONGITUDINAL if longitudinal else 0)
    self.assertEqual(self.safety.set_safety_hooks(Panda.SAFETY_HYUNDAI_COMMUNITY, param), 0)
    self.safety.init_tests()
    self.trqi = trqi

  def _common_rx(self, longitudinal: bool):
    for msg in (self.packer.msg_081(False), self.packer.msg_165(), self.packer.msg_1f1(False),
                self.packer.msg_260(False, False, False), self.packer.msg_2b0(), self.packer.msg_329(1)):
      self.assertTrue(self._rx(msg))
    if self.trqi:
      self.assertTrue(self._rx(self.packer.msg_243()))
    if longitudinal:
      self.assertTrue(self._rx(self.packer.msg_201(750)))

  def test_selected_heartbeat_and_timeout(self):
    for trqi in (False, True):
      for longitudinal in (False, True):
        with self.subTest(trqi=trqi, longitudinal=longitudinal):
          self._setup_mode(trqi, longitudinal)
          self.safety.set_timer(1000000)
          self._common_rx(longitudinal)
          # The other actuator's traffic cannot satisfy the selected heartbeat.
          self.assertTrue(self._rx(self.packer.msg_22f() if trqi else self.packer.msg_241()))
          self.assertFalse(self.safety.safety_config_valid())
          self.assertTrue(self._rx(self.packer.msg_241() if trqi else self.packer.msg_22f()))
          self.safety.safety_tick_current_safety_config()
          self.assertTrue(self.safety.safety_config_valid())
          self.safety.set_timer(2100001)
          self._common_rx(longitudinal)
          self.assertTrue(self._rx(self.packer.msg_22f() if trqi else self.packer.msg_241()))
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick_current_safety_config()
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertFalse(self.safety.safety_config_valid())

  def test_either_brake_signal_disables_controls(self):
    for trqi in (False, True):
      for longitudinal in (False, True):
        for ems_dct2, ems2 in ((False, 2), (True, 1), (True, 2)):
          with self.subTest(trqi=trqi, longitudinal=longitudinal, ems_dct2=ems_dct2, ems2=ems2):
            self._setup_mode(trqi, longitudinal)
            self._rx(self.packer.msg_081(False))
            self._rx(self.packer.msg_329(1))
            self.safety.set_controls_allowed(True)
            self._rx(self.packer.msg_081(False))
            self._rx(self.packer.msg_329(1))
            self.assertTrue(self.safety.get_controls_allowed())
            self._rx(self.packer.msg_081(ems_dct2))
            self._rx(self.packer.msg_329(ems2))
            self.assertFalse(self.safety.get_controls_allowed())

  def test_one_released_brake_signal_does_not_hide_the_other(self):
    self._setup_mode(True, True)
    self._rx(self.packer.msg_1f1(moving=True))
    for pressed, released in ((self.packer.msg_329(2), lambda: self.packer.msg_081(False)),
                              (self.packer.msg_081(True), lambda: self.packer.msg_329(1))):
      self._rx(pressed)
      for _ in range(5):
        self.safety.set_controls_allowed(True)
        self._rx(released())
        self.assertFalse(self.safety.get_controls_allowed())
      self._rx(self.packer.msg_081(False))
      self._rx(self.packer.msg_329(1))
      self.safety.set_controls_allowed(True)
      self._rx(self.packer.msg_081(False))
      self.assertTrue(self.safety.get_controls_allowed())

  def test_light_press_blocks_active_torque(self):
    self._setup_mode(True, True)
    self.assertTrue(self._tx(self.packer.msg_232_trqi(0, False, False, counter=0)))
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._tx(self.packer.msg_232_trqi(16, True, True, counter=1)))
    self._rx(self.packer.msg_329(2))
    self.assertFalse(self._tx(self.packer.msg_232_trqi(16, True, True, counter=2)))
    self.assertTrue(self._tx(self.packer.msg_232_trqi(0, False, False, counter=2)))

  def test_brake_signals_reset_with_the_mode(self):
    self._setup_mode(True, True)
    self._rx(self.packer.msg_329(2))
    self._rx(self.packer.msg_081(True))
    self._setup_mode(True, True)
    self._rx(self.packer.msg_1f1(moving=True))
    self.safety.set_controls_allowed(True)
    self._rx(self.packer.msg_1f1(moving=True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_lost_ems2_disables_controls(self):
    self._setup_mode(True, False)
    self.safety.set_timer(1000000)
    self._common_rx(False)
    self._rx(self.packer.msg_241())
    self.safety.safety_tick_current_safety_config()
    self.assertTrue(self.safety.safety_config_valid())
    self.safety.set_timer(2100001)
    for msg in (self.packer.msg_081(False), self.packer.msg_165(), self.packer.msg_1f1(False),
                self.packer.msg_260(False, False, False), self.packer.msg_2b0(), self.packer.msg_241(),
                self.packer.msg_243()):
      self._rx(msg)
    self.safety.set_controls_allowed(True)
    self.safety.safety_tick_current_safety_config()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_trqi_heartbeat_crc_and_counter(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        self._setup_mode(True, longitudinal)
        self.safety.set_controls_allowed(True)
        self.assertFalse(self._rx(self.packer.msg_241(corrupt_crc=True)))
        self.assertFalse(self.safety.get_controls_allowed())
        self.assertTrue(self._rx(self.packer.msg_241()))
        self.safety.set_controls_allowed(True)
        for _ in range(5):
          self._rx(self.packer.msg_241(counter=2))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_trqi_driver_torque_message_is_required(self):
    self._setup_mode(True, False)
    self.safety.set_timer(1000000)
    for msg in (self.packer.msg_081(False), self.packer.msg_165(), self.packer.msg_1f1(False),
                self.packer.msg_260(False, False, False), self.packer.msg_2b0(), self.packer.msg_329(1),
                self.packer.msg_241()):
      self.assertTrue(self._rx(msg))
    self.assertFalse(self.safety.safety_config_valid())
    self.assertTrue(self._rx(self.packer.msg_243()))
    self.safety.safety_tick_current_safety_config()
    self.assertTrue(self.safety.safety_config_valid())

  def test_trqi_driver_torque_crc_and_counter(self):
    self._setup_mode(True, False)
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._rx(self.packer.msg_243(corrupt_crc=True)))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertTrue(self._rx(self.packer.msg_243()))
    self.safety.set_controls_allowed(True)
    for _ in range(5):
      self._rx(self.packer.msg_243(counter=7))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_ssc_heartbeat_preserves_checksum_and_counter_checks(self):
    for longitudinal in (False, True):
      with self.subTest(longitudinal=longitudinal):
        self._setup_mode(False, longitudinal)
        msg = self.packer.msg_22f()
        dat = bytearray(msg.data[0:8])
        dat[0] ^= 0xFF
        self.safety.set_controls_allowed(True)
        self.assertEqual(bool(self._rx(common.make_msg(1, 0x22F, 8, bytes(dat)))), longitudinal)
        self.assertEqual(bool(self.safety.get_controls_allowed()), longitudinal)
        valid = self.packer.msg_22f()
        self.assertTrue(self._rx(valid))
        self.safety.set_controls_allowed(True)
        for _ in range(5):
          self._rx(valid)
        self.assertFalse(self.safety.get_controls_allowed())

  def test_only_selected_steering_command_is_allowed(self):
    for trqi in (False, True):
      for longitudinal in (False, True):
        with self.subTest(trqi=trqi, longitudinal=longitudinal):
          self._setup_mode(trqi, longitudinal)
          ssc = common.make_msg(1, 0x22E, 5, b"\x00" * 5)
          trqi_msg = self.packer.msg_232_trqi(0, False, False, counter=0)
          self.assertEqual(self._tx(ssc), not trqi)
          self.assertEqual(self._tx(trqi_msg), trqi)
          gas = self.packer.msg_200_gas_cmd(False, 0, 0, counter=0)
          self.assertEqual(self._tx(gas), longitudinal)


if __name__ == "__main__":
  unittest.main()
