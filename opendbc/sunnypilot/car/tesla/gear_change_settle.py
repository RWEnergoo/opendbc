"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

# 1s at the 100Hz carcontroller
GEAR_CHANGE_SETTLE_FRAMES = 100


class GearChangeSettle:
  """Holds lateral off briefly after a gear change.

  Shifting hands the EPS back and forth between the car's own parking assist and us. Steering
  again straight away made the car yank the wheel toward centre: harder than openpilot ever
  actuates, always centring, and regardless of where the wheel stood. That is the EPS doing it,
  not our angle request - openpilot steers to a requested angle and has no notion of "centre".
  So rather than guess which Tesla behaviour fires, we simply stay off the wheel for a moment
  and let it settle. Found on the road, 2026-11-03.
  """

  def __init__(self, settle_frames: int = GEAR_CHANGE_SETTLE_FRAMES):
    self.settle_frames = settle_frames
    self.gear_prev = None
    self.frames_left = 0

  def update(self, lat_active: bool, gear) -> bool:
    # the first gear we ever see is not a change
    if self.gear_prev is not None and gear != self.gear_prev:
      self.frames_left = self.settle_frames
    self.gear_prev = gear

    if self.frames_left > 0:
      self.frames_left -= 1
      return False

    return lat_active
