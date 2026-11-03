"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.sunnypilot.car.tesla.gear_change_settle import GearChangeSettle, GEAR_CHANGE_SETTLE_FRAMES


class TestGearChangeSettle:
  def test_first_gear_seen_is_not_a_change(self):
    settle = GearChangeSettle()
    assert settle.update(True, "drive")

  def test_steady_gear_passes_through(self):
    settle = GearChangeSettle()
    settle.update(True, "drive")
    for _ in range(1000):
      assert settle.update(True, "drive")

  def test_gear_change_holds_lateral_off_for_the_settle_window(self):
    # measured on the road: latActive went true in the same 0.1s as the shift into drive
    settle = GearChangeSettle()
    settle.update(True, "reverse")
    for i in range(GEAR_CHANGE_SETTLE_FRAMES):
      assert not settle.update(True, "drive"), f"lateral came back after {i} frames"
    assert settle.update(True, "drive")

  def test_a_second_change_restarts_the_window(self):
    settle = GearChangeSettle()
    settle.update(True, "park")
    for _ in range(GEAR_CHANGE_SETTLE_FRAMES // 2):
      settle.update(True, "reverse")
    for _ in range(GEAR_CHANGE_SETTLE_FRAMES):
      assert not settle.update(True, "drive")
    assert settle.update(True, "drive")

  def test_it_never_turns_lateral_on(self):
    settle = GearChangeSettle()
    settle.update(False, "drive")
    for _ in range(500):
      assert not settle.update(False, "drive")

  def test_lateral_off_during_the_window_stays_off_after_it(self):
    settle = GearChangeSettle()
    settle.update(True, "reverse")
    for _ in range(GEAR_CHANGE_SETTLE_FRAMES):
      settle.update(True, "drive")
    assert not settle.update(False, "drive")
