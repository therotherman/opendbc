"""Simulated stalk-ACC: lead approach/follow/clear/resume, caps, overrides."""
from opendbc.car.tesla.preap.stalk_acc import StalkACC, DECEL_SET, RES_ACCEL


def run(acc, frames, *, accel, v_ego, set_speed, max_speed=65.0, start=0, **kw):
  """Step the controller; stock cruise obeys each step (readback moves)."""
  steps = []
  for i in range(frames):
    btn = acc.update(frame=start + i, active=True, accel=accel,
                     v_ego_units=v_ego, set_speed_units=set_speed,
                     max_speed_units=max_speed, speed_units="MPH",
                     di_cruise_state="ENABLED", gas_pressed=False,
                     brake_pressed=False, **kw)
    if btn is not None:
      steps.append((start + i, btn))
      set_speed += -1 if btn == DECEL_SET else 1
  return steps, set_speed


def test_lead_approach_steps_down():
  steps, set_speed = run(StalkACC(), 300, accel=-0.8, v_ego=65.0, set_speed=65.0)
  assert steps and all(b == DECEL_SET for _, b in steps)
  assert set_speed < 65.0
  # rate limited: no two steps closer than 50 frames at this decel
  assert all(b - a >= 50 for (a, _), (b, _) in zip(steps, steps[1:]))


def test_follow_steady_holds():
  steps, set_speed = run(StalkACC(), 500, accel=0.0, v_ego=45.0, set_speed=45.0)
  assert steps == [] and set_speed == 45.0


def test_clear_resumes_toward_max_never_above():
  # ego tracks set speed as stock cruise accelerates the car
  acc, set_speed, steps = StalkACC(), 45.0, []
  for i in range(3000):
    btn = acc.update(frame=i, active=True, accel=0.8, v_ego_units=set_speed,
                     set_speed_units=set_speed, max_speed_units=65.0,
                     speed_units="MPH", di_cruise_state="ENABLED",
                     gas_pressed=False, brake_pressed=False)
    if btn is not None:
      steps.append((i, btn)); set_speed += 1
  assert steps and all(b == RES_ACCEL for _, b in steps)
  assert set_speed == 65.0  # capped exactly at driver max


def test_never_steps_below_cruise_minimum():
  acc, set_speed = StalkACC(), 30.0
  for i in range(3000):
    btn = acc.update(frame=i, active=True, accel=-1.5, v_ego_units=set_speed,
                     set_speed_units=set_speed, max_speed_units=65.0,
                     speed_units="MPH", di_cruise_state="ENABLED",
                     gas_pressed=False, brake_pressed=False)
    if btn is not None:
      set_speed -= 1
  assert set_speed == 18.0  # MPH stock-cruise floor; driver must brake below


def test_unanswered_steps_pause():
  acc = StalkACC()
  steps = []
  for i in range(2000):  # readback never moves: cruise not listening
    btn = acc.update(frame=i, active=True, accel=-0.8, v_ego_units=65.0,
                     set_speed_units=65.0, max_speed_units=65.0,
                     speed_units="MPH", di_cruise_state="ENABLED",
                     gas_pressed=False, brake_pressed=False)
    if btn is not None:
      steps.append(i)
  # 4 steps, 5 s pause, then it may retry -- never a runaway stream
  assert steps[:4] == [0, 50, 100, 150]
  assert steps[4] - steps[3] >= 500  # pause, then bounded retry


def test_overrides_stop_stepping():
  for kw in ({"gas_pressed": True}, {"brake_pressed": True}):
    acc = StalkACC()
    btn = acc.update(frame=1000, active=True, accel=-1.0, v_ego_units=65.0,
                     set_speed_units=65.0, max_speed_units=65.0,
                     speed_units="MPH", di_cruise_state="ENABLED",
                     **{"gas_pressed": False, "brake_pressed": False, **kw})
    assert btn is None
  acc = StalkACC()
  assert acc.update(frame=1000, active=True, accel=-1.0, v_ego_units=65.0,
                    set_speed_units=65.0, max_speed_units=65.0,
                    speed_units="MPH", di_cruise_state="STANDBY",
                    gas_pressed=False, brake_pressed=False) is None
  assert acc.update(frame=1000, active=False, accel=-1.0, v_ego_units=65.0,
                    set_speed_units=65.0, max_speed_units=65.0,
                    speed_units="MPH", di_cruise_state="ENABLED",
                    gas_pressed=False, brake_pressed=False) is None


def test_driver_stalk_wins():
  acc = StalkACC()
  acc.note_driver_stalk(frame=100)
  steps, _ = run(acc, 200, accel=-0.8, v_ego=65.0, set_speed=65.0, start=100)
  assert steps == []  # 3 s driver-wins pause covers the window


def test_kph_units():
  acc = StalkACC()
  btn = acc.update(frame=1000, active=True, accel=-0.8, v_ego_units=100.0,
                   set_speed_units=100.0, max_speed_units=100.0,
                   speed_units="KPH", di_cruise_state="ENABLED",
                   gas_pressed=False, brake_pressed=False)
  assert btn == DECEL_SET
