#!/usr/bin/env python3
"""DI_state layout regression (Eric, comma 4 tester, 2026-12-18).

Car set to 28 mph displayed 14 mph on the comma. tesla_preap.dbc had the
pre-19.16 layout (DI_cruiseSet 32|9 scale 0.5, DI_digitalSpeed 48|8);
tesla-unity's tesla_can.dbc — the layout these cars actually send — swaps
them (DI_digitalSpeed 32|8, DI_cruiseSet 48|8, both scale 1). Reading
actual speed (28) through the old cruiseSet field halved it to 14, and
stalk-ACC readback would have tracked road speed, not set speed.
"""
import unittest

from opendbc.can import CANParser


def parse_di_state(digital_speed, cruise_set):
  parser = CANParser("tesla_preap", [("DI_state", 0)], 0)
  data = bytearray(8)
  data[4] = digital_speed  # bits 32-39
  data[6] = cruise_set     # bits 48-55
  parser.update([(0, [(872, bytes(data), 0)])])
  return parser.vl["DI_state"]


class TestDIStateLayout(unittest.TestCase):
  def test_set_28_displays_28(self):
    vl = parse_di_state(digital_speed=28, cruise_set=28)
    self.assertEqual(vl["DI_cruiseSet"], 28)
    self.assertEqual(vl["DI_digitalSpeed"], 28)

  def test_cruise_set_is_not_road_speed(self):
    # Slowing for traffic: road 20, set still 28. Readback must stay 28.
    vl = parse_di_state(digital_speed=20, cruise_set=28)
    self.assertEqual(vl["DI_cruiseSet"], 28)
    self.assertEqual(vl["DI_digitalSpeed"], 20)

  def test_one_stalk_step_moves_readback_one_unit(self):
    self.assertEqual(parse_di_state(28, 27)["DI_cruiseSet"], 27)
    self.assertEqual(parse_di_state(28, 29)["DI_cruiseSet"], 29)


if __name__ == "__main__":
  unittest.main()
