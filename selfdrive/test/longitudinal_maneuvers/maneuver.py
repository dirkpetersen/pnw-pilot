import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import Plant

# stophold2pnw: the planner holds a released stop for one 0.05 s frame. A literal on purpose: a longer hold in
# stop_hold.py must fail this harness so a person decides, not pass because the harness follows the constant.
MAX_NOT_STARTING_FRAMES = 1


class Maneuver:
  def __init__(self, title, duration, **kwargs):
    # Was tempted to make a builder class
    self.distance_lead = kwargs.get("initial_distance_lead", 200.0)
    self.speed = kwargs.get("initial_speed", 0.0)
    self.lead_relevancy = kwargs.get("lead_relevancy", 0)

    self.breakpoints = kwargs.get("breakpoints", [0.0, duration])
    self.speed_lead_values = kwargs.get("speed_lead_values", [0.0 for i in range(len(self.breakpoints))])
    self.prob_lead_values = kwargs.get("prob_lead_values", [1.0 for i in range(len(self.breakpoints))])
    self.prob_throttle_values = kwargs.get("prob_throttle_values", [1.0 for i in range(len(self.breakpoints))])
    self.cruise_values = kwargs.get("cruise_values", [50.0 for i in range(len(self.breakpoints))])
    self.pitch_values = kwargs.get("pitch_values", [0.0 for i in range(len(self.breakpoints))])
    # lead2pnw: the model's lead. Default: none (prob 0, radar alone), so the old maneuvers test the radar reaction.
    # A speed profile (model_speed_lead_values / model_breakpoints, seen up to 10 s ahead) or model_lead_fn(t) -> (v, a)
    # at LEAD_T_IDXS gives the MPC a model lead, right or wrong (commaai 783741475 adversarial maneuvers).
    self.model_breakpoints = kwargs.get("model_breakpoints", self.breakpoints)
    self.model_speed_lead_values = kwargs.get("model_speed_lead_values", None)
    self.model_lead_fn = kwargs.get("model_lead_fn", None)

    self.only_lead2 = kwargs.get("only_lead2", False)
    self.only_radar = kwargs.get("only_radar", False)
    self.ensure_start = kwargs.get("ensure_start", False)
    self.ensure_slowdown = kwargs.get("ensure_slowdown", False)
    self.enabled = kwargs.get("enabled", True)
    self.e2e = kwargs.get("e2e", False)
    self.personality = kwargs.get("personality", 0)
    self.force_decel = kwargs.get("force_decel", False)
    self.radar_track = kwargs.get("radar_track", False)  # lead2pnw

    self.duration = duration
    self.title = title

  def evaluate(self):
    plant = Plant(
      lead_relevancy=self.lead_relevancy,
      speed=self.speed,
      distance_lead=self.distance_lead,
      enabled=self.enabled,
      only_lead2=self.only_lead2,
      only_radar=self.only_radar,
      e2e=self.e2e,
      personality=self.personality,
      force_decel=self.force_decel,
      radar_track=self.radar_track,
    )

    valid = True
    logs = []
    not_starting_frames = 0
    while plant.current_time < self.duration:
      speed_lead = np.interp(plant.current_time, self.breakpoints, self.speed_lead_values)
      prob_lead = np.interp(plant.current_time, self.breakpoints, self.prob_lead_values)
      cruise = np.interp(plant.current_time, self.breakpoints, self.cruise_values)
      pitch = np.interp(plant.current_time, self.breakpoints, self.pitch_values)
      prob_throttle = np.interp(plant.current_time, self.breakpoints, self.prob_throttle_values)
      model_lead = None
      if self.model_lead_fn is not None:
        model_lead = self.model_lead_fn(plant.current_time)
      elif self.model_speed_lead_values is not None:
        t_future = plant.current_time + np.asarray(ModelConstants.LEAD_T_IDXS)
        model_v = np.interp(t_future, self.model_breakpoints, self.model_speed_lead_values)
        model_a = (model_v - np.interp(t_future - DT_MDL, self.model_breakpoints, self.model_speed_lead_values)) / DT_MDL
        model_lead = (model_v, model_a)
      log = plant.step(speed_lead, prob_lead, cruise, pitch, prob_throttle, model_lead=model_lead)

      d_rel = log['distance_lead'] - log['distance'] if self.lead_relevancy else 200.
      v_rel = speed_lead - log['speed'] if self.lead_relevancy else 0.
      log['d_rel'] = d_rel
      log['v_rel'] = v_rel
      logs.append(np.array([plant.current_time,
                            log['distance'],
                            log['distance_lead'],
                            log['speed'],
                            speed_lead,
                            log['acceleration'],
                            log['d_rel']]))

      if d_rel < .4 and (self.only_radar or prob_lead > 0.5):
        print("Crashed!!!!")
        valid = False

      # one plant step = one planner frame; allow MAX_NOT_STARTING_FRAMES in a row (commaai 783741475 allows 0.5 s here)
      not_starting_frames = not_starting_frames + 1 if self.ensure_start and log['v_rel'] > 0 and log['acceleration'] < 1e-3 else 0
      if not_starting_frames > MAX_NOT_STARTING_FRAMES:
        print('LongitudinalPlanner not starting!')
        valid = False

    if self.ensure_slowdown and log['speed'] > 5.5:
      print('LongitudinalPlanner not slowing down!')
      valid = False

    if self.force_decel and log['speed'] > 1e-1 and log['acceleration'] > -0.04:
      print('Not stopping with force decel')
      valid = False


    print("maneuver end", valid)
    return valid, np.array(logs)
