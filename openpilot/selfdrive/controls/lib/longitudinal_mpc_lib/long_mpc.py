#!/usr/bin/env python3
import os
import time
import math
import struct
import numpy as np
from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MIN
from openpilot.common.realtime import DT_MDL
from openpilot.common.stop_go_params import DEFAULT_STRENGTH
from openpilot.common.swaglog import cloudlog
# WARNING: imports outside of constants will not trigger a rebuild
from openpilot.selfdrive.modeld.constants import index_function
from openpilot.selfdrive.controls.radar_constants import LEAD_ACCEL_TAU
from openpilot.selfdrive.carrot.traffic_stop import get_traffic_stop_distance_adjust, get_traffic_stop_obstacle_distance
from openpilot.selfdrive.controls.lib.longitudinal_preview import LEAD_ACCEL_MIN_TRACK_FRAMES, LeadAccelResponseState, get_lead_accel_mpc_request
from openpilot.selfdrive.controls.lib.longitudinal_cutout import cutout_obstacle_relief
from openpilot.selfdrive.controls.lib.longitudinal_gap_recovery import LeadGapState, displayed_follow_distance
from openpilot.selfdrive.controls.lib.longitudinal_braking_gap import LeadComfortState, braking_gap_reference, comfort_path_has_reserve
from openpilot.selfdrive.carrot.radar_motion.lane_change_gap import LaneChangeGapPlan
from openpilot.selfdrive.controls.lib import lead_close_brake

if __name__ == '__main__':  # generating code
  from acados.acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver
else:
  from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx import AcadosOcpSolverCython

from casadi import SX, vertcat

MODEL_NAME = 'long'
LONG_MPC_DIR = os.path.dirname(os.path.abspath(__file__))
EXPORT_DIR = os.path.join(LONG_MPC_DIR, "c_generated_code")
JSON_FILE = os.path.join(LONG_MPC_DIR, "acados_ocp_long.json")

SOURCES = ['lead0', 'lead1', 'cruise', 'e2e']

X_DIM = 3
U_DIM = 1
PARAM_DIM = 8
COST_E_DIM = 5
COST_DIM = COST_E_DIM + 1
CONSTR_DIM = 4

X_EGO_OBSTACLE_COST = 5.
X_EGO_COST = 0.
V_EGO_COST = 0.
A_EGO_COST = 0.
J_EGO_COST = 20.0
A_CHANGE_COST = 200.
A_CHANGE_COST_STARTING = 10. #30.
DANGER_ZONE_COST = 100.
CRASH_DISTANCE = .25
LEAD_DANGER_FACTOR = 0.8 # 0.75
MOVING_LEAD_DANGER_MAX = 0.9
LIMIT_COST = 1e6
ACADOS_SOLVER_TYPE = 'SQP_RTI'


# Fewer timestamps don't hurt performance and lead to
# much better convergence of the MPC with low iterations
N = 12
MAX_T = 10.0
T_IDXS_LST = [index_function(idx, max_val=MAX_T, max_idx=N) for idx in range(N+1)]

T_IDXS = np.array(T_IDXS_LST)
FCW_IDXS = T_IDXS < 5.0
PRED_DANGER_IDXS = (T_IDXS > 0.2) & (T_IDXS < 3.0)
T_DIFFS = np.diff(T_IDXS, prepend=[0.])
A_CHANGE_FACTORS = tuple(np.interp(t, [0.0, 1.0, 2.0], [1.0, 1.0, 0.0]) for t in T_IDXS[:N])
COMFORT_BRAKE = 2.5
STOP_DISTANCE = 6.0

def get_jerk_factor(personality=log.LongitudinalPersonality.standard):
  if personality==log.LongitudinalPersonality.moreRelaxed:
    return 1.0
  elif personality==log.LongitudinalPersonality.relaxed:
    return 1.0
  elif personality==log.LongitudinalPersonality.standard:
    return 1.0
  elif personality==log.LongitudinalPersonality.aggressive:
    return 0.5
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def get_a_change_cost(prev_accel_constraint: bool, a_change_cost_starting: float,
                      response_factor: float = 1.0) -> float:
  base_cost = A_CHANGE_COST if prev_accel_constraint else a_change_cost_starting
  return float(base_cost * np.clip(response_factor, 0.0, 1.0))


def get_T_FOLLOW(personality=log.LongitudinalPersonality.standard):
  if personality==log.LongitudinalPersonality.moreRelaxed:
    return 2.0
  elif personality==log.LongitudinalPersonality.relaxed:
    return 1.75
  elif personality==log.LongitudinalPersonality.standard:
    return 1.45
  elif personality==log.LongitudinalPersonality.aggressive:
    return 1.25
  else:
    raise NotImplementedError("Longitudinal personality not supported")

def get_stopped_equivalence_factor(v_lead):
  return (v_lead**2) / (2 * COMFORT_BRAKE)

def moving_lead_danger_factors(lead_speeds, safe_distances, v_rel):
  # The solver compares gap + E with factor * S. To protect 80% of the
  # physical following distance S - E, add (1 - factor) * E / S. Estimate
  # S from the previous plan and cap the correction at each prediction node.
  equivalent = get_stopped_equivalence_factor(lead_speeds)
  valid = (lead_speeds > 0.) & np.isfinite(equivalent) & (safe_distances > 0.) & np.isfinite(safe_distances)
  ratio = np.divide(equivalent, safe_distances, out=np.zeros_like(equivalent), where=valid)
  increase = np.minimum((1. - LEAD_DANGER_FACTOR) * ratio, MOVING_LEAD_DANGER_MAX - LEAD_DANGER_FACTOR)
  # Use measured closing speed, not the filtered ego plan. Fade in between
  # 0.1 and 0.8 m/s so a noisy or opening gap cannot request the full change.
  closing = np.interp(-v_rel, [0.1, 0.8], [0., 1.])
  return LEAD_DANGER_FACTOR + closing * increase

def get_safe_obstacle_distance(v_ego, t_follow=None, comfort_brake=COMFORT_BRAKE, stop_distance=STOP_DISTANCE):
  if t_follow is None:
    t_follow = get_T_FOLLOW()
  return (v_ego**2) / (2 * comfort_brake) + t_follow * v_ego + stop_distance

def desired_follow_distance(v_ego, v_lead, comfort_brake, stop_distance, t_follow=None):
  if t_follow is None:
    t_follow = get_T_FOLLOW()
  return get_safe_obstacle_distance(v_ego, t_follow, comfort_brake, stop_distance) - get_stopped_equivalence_factor(v_lead)


def gen_long_model():
  model = AcadosModel()
  model.name = MODEL_NAME

  # set up states & controls
  x_ego = SX.sym('x_ego')
  v_ego = SX.sym('v_ego')
  a_ego = SX.sym('a_ego')
  model.x = vertcat(x_ego, v_ego, a_ego)

  # controls
  j_ego = SX.sym('j_ego')
  model.u = vertcat(j_ego)

  # xdot
  x_ego_dot = SX.sym('x_ego_dot')
  v_ego_dot = SX.sym('v_ego_dot')
  a_ego_dot = SX.sym('a_ego_dot')
  model.xdot = vertcat(x_ego_dot, v_ego_dot, a_ego_dot)

  # live parameters
  a_min = SX.sym('a_min')
  a_max = SX.sym('a_max')
  x_obstacle = SX.sym('x_obstacle')
  prev_a = SX.sym('prev_a')
  lead_t_follow = SX.sym('lead_t_follow')
  lead_danger_factor = SX.sym('lead_danger_factor')
  comfort_brake = SX.sym('comfort_brake')
  stop_distance = SX.sym('stop_distance')
  model.p = vertcat(a_min, a_max, x_obstacle, prev_a, lead_t_follow, lead_danger_factor, comfort_brake, stop_distance)

  # dynamics model
  f_expl = vertcat(v_ego, a_ego, j_ego)
  model.f_impl_expr = model.xdot - f_expl
  model.f_expl_expr = f_expl
  return model


def gen_long_ocp():
  ocp = AcadosOcp()
  ocp.model = gen_long_model()

  Tf = T_IDXS[-1]

  # set dimensions
  ocp.dims.N = N

  # set cost module
  ocp.cost.cost_type = 'NONLINEAR_LS'
  ocp.cost.cost_type_e = 'NONLINEAR_LS'

  QR = np.zeros((COST_DIM, COST_DIM))
  Q = np.zeros((COST_E_DIM, COST_E_DIM))

  ocp.cost.W = QR
  ocp.cost.W_e = Q

  x_ego, v_ego, a_ego = ocp.model.x[0], ocp.model.x[1], ocp.model.x[2]
  j_ego = ocp.model.u[0]

  a_min, a_max = ocp.model.p[0], ocp.model.p[1]
  x_obstacle = ocp.model.p[2]
  prev_a = ocp.model.p[3]
  lead_t_follow = ocp.model.p[4]
  lead_danger_factor = ocp.model.p[5]
  comfort_brake = ocp.model.p[6]
  stop_distance = ocp.model.p[7]

  ocp.cost.yref = np.zeros((COST_DIM, ))
  ocp.cost.yref_e = np.zeros((COST_E_DIM, ))

  desired_dist_comfort = get_safe_obstacle_distance(v_ego, lead_t_follow, comfort_brake, stop_distance)

  # The main cost in normal operation is how close you are to the "desired" distance
  # from an obstacle at every timestep. This obstacle can be a lead car
  # or other object. In e2e mode we can use x_position targets as a cost
  # instead.
  costs = [((x_obstacle - x_ego) - (desired_dist_comfort)) / (v_ego + 10.),
           x_ego,
           v_ego,
           a_ego,
           a_ego - prev_a,
           j_ego]
  ocp.model.cost_y_expr = vertcat(*costs)
  ocp.model.cost_y_expr_e = vertcat(*costs[:-1])

  # Constraints on speed, acceleration and desired distance to
  # the obstacle, which is treated as a slack constraint so it
  # behaves like an asymmetrical cost.
  constraints = vertcat(v_ego,
                        (a_ego - a_min),
                        (a_max - a_ego),
                        ((x_obstacle - x_ego) - lead_danger_factor * (desired_dist_comfort)) / (v_ego + 10.))
  ocp.model.con_h_expr = constraints

  x0 = np.zeros(X_DIM)
  ocp.constraints.x0 = x0
  ocp.parameter_values = np.array([-1.2, 1.2, 0.0, 0.0, lead_t_follow, LEAD_DANGER_FACTOR, comfort_brake, stop_distance])


  # We put all constraint cost weights to 0 and only set them at runtime
  cost_weights = np.zeros(CONSTR_DIM)
  ocp.cost.zl = cost_weights
  ocp.cost.Zl = cost_weights
  ocp.cost.Zu = cost_weights
  ocp.cost.zu = cost_weights

  ocp.constraints.lh = np.zeros(CONSTR_DIM)
  ocp.constraints.uh = 1e4*np.ones(CONSTR_DIM)
  ocp.constraints.idxsh = np.arange(CONSTR_DIM)

  # The HPIPM solver can give decent solutions even when it is stopped early
  # Which is critical for our purpose where compute time is strictly bounded
  # We use HPIPM in the SPEED_ABS mode, which ensures fastest runtime. This
  # does not cause issues since the problem is well bounded.
  ocp.solver_options.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
  ocp.solver_options.hessian_approx = 'GAUSS_NEWTON'
  ocp.solver_options.integrator_type = 'ERK'
  ocp.solver_options.nlp_solver_type = ACADOS_SOLVER_TYPE
  ocp.solver_options.qp_solver_cond_N = 1

  # More iterations take too much time and less lead to inaccurate convergence in
  # some situations. Ideally we would run just 1 iteration to ensure fixed runtime.
  ocp.solver_options.qp_solver_iter_max = 10
  ocp.solver_options.qp_tol = 1e-3

  # set prediction horizon
  ocp.solver_options.tf = Tf
  ocp.solver_options.shooting_nodes = T_IDXS

  ocp.code_export_directory = EXPORT_DIR
  return ocp


class LongitudinalMpc:
  def __init__(self, mode='acc', dt=DT_MDL):
    self.mode = mode
    self.dt = dt
    self.solver = AcadosOcpSolverCython(MODEL_NAME, ACADOS_SOLVER_TYPE, N)

    self.a_change_cost = A_CHANGE_COST
    self.jerk_cost_factor = 1.0
    self.lead_accel_response_active = False
    self.lead_accel_response_level = 0

    self.reset()
    self.source = SOURCES[2]

    self.t_follow = 1.0
    self.desired_distance = 0.0
    self.base_desired_distances = np.zeros(2)
    self.lead_danger_factor = LEAD_DANGER_FACTOR
    self.predicted_danger_margin = 1e3


  def reset(self):
    self._cost_key = None
    self._cost_solver = None
    # self.solver = AcadosOcpSolverCython(MODEL_NAME, ACADOS_SOLVER_TYPE, N)
    self.solver.reset()
    # self.solver.options_set('print_level', 2)
    self.v_solution = np.zeros(N+1)
    self.a_solution = np.zeros(N+1)
    self.prev_a = np.array(self.a_solution)
    self.j_solution = np.zeros(N)
    self.yref = np.zeros((N+1, COST_DIM))
    for i in range(N):
      self.solver.cost_set(i, "yref", self.yref[i])
    self.solver.cost_set(N, "yref", self.yref[N][:COST_E_DIM])
    self.x_sol = np.zeros((N+1, X_DIM))
    self.u_sol = np.zeros((N,1))
    self.params = np.zeros((N+1, PARAM_DIM))
    for i in range(N+1):
      self.solver.set(i, 'x', np.zeros(X_DIM))
    self.last_cloudlog_t = 0
    self.status = False
    self.crash_cnt = 0.0
    self.predicted_danger_margin = 1e3
    self.solution_status = 0
    self.lead_accel_response_active = False
    self.lead_accel_response_level = 0
    # timers
    self.lead_response_state = LeadAccelResponseState()
    self.lead_gap_states = (LeadGapState(), LeadGapState())
    self.lead_comfort_states = (LeadComfortState(), LeadComfortState())
    self.lead_gap_margins = np.zeros((N+1, 2))
    self.close_extra = 0.0
    self.solve_time = 0.0
    self.time_qp_solution = 0.0
    self.time_linearization = 0.0
    self.time_integrator = 0.0
    self.x0 = np.zeros(X_DIM)
    self.set_weights()

  def set_cost_weights(self, cost_weights, constraint_cost_weights):
    # Compare the actual double values (including signed zero), not a rounded
    # tuning key. Reset and solver replacement must always resend the costs.
    values = (*cost_weights, *constraint_cost_weights)
    key = (self.mode, struct.pack('10d', *values)) if all(map(math.isfinite, values)) else None
    if key is not None and key == self._cost_key and self.solver is self._cost_solver:
      return
    self._cost_key = None
    W = np.asfortranarray(np.diag(cost_weights))
    for i in range(N):
      # TODO don't hardcode A_CHANGE_COST idx
      # reduce the cost on (a-a_prev) later in the horizon.
      W[4,4] = cost_weights[4] * A_CHANGE_FACTORS[i]
      self.solver.cost_set(i, 'W', W)
    # Setting the slice without the copy make the array not contiguous,
    # causing issues with the C interface.
    self.solver.cost_set(N, 'W', np.copy(W[:COST_E_DIM, :COST_E_DIM]))

    # Set L2 slack cost on lower bound constraints
    Zl = np.array(constraint_cost_weights)
    for i in range(N):
      self.solver.cost_set(i, 'Zl', Zl)
    self._cost_key = key
    self._cost_solver = self.solver

  def set_weights(self, prev_accel_constraint=True,
                  personality=log.LongitudinalPersonality.standard,
                  jerk_factor=1.0,
                  a_change_cost_starting=A_CHANGE_COST_STARTING,
                  a_change_cost_factor=1.0,
                  jerk_cost_factor=1.0,
                  obstacle_cost_factor=1.0):
    #jerk_factor = get_jerk_factor(personality)
    if self.mode == 'acc':
      a_change_cost = get_a_change_cost(
        prev_accel_constraint, a_change_cost_starting, a_change_cost_factor,
      )
      applied_jerk_cost_factor = float(np.clip(jerk_cost_factor, 0.0, 1.0))
      cost_weights = [X_EGO_OBSTACLE_COST * obstacle_cost_factor, X_EGO_COST, V_EGO_COST, A_EGO_COST,
                      a_change_cost, jerk_factor * applied_jerk_cost_factor * J_EGO_COST]
      constraint_cost_weights = [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST]
    elif self.mode == 'blended':
      a_change_cost = 40.0 if prev_accel_constraint else 0
      cost_weights = [0., 0.1, 0.2, 5.0, a_change_cost, 1.0]
      constraint_cost_weights = [LIMIT_COST, LIMIT_COST, LIMIT_COST, DANGER_ZONE_COST]
    else:
      raise NotImplementedError(f'Planner mode {self.mode} not recognized in planner cost set')
    self.a_change_cost = float(a_change_cost)
    self.jerk_cost_factor = float(applied_jerk_cost_factor if self.mode == 'acc' else 1.0)
    self.set_cost_weights(cost_weights, constraint_cost_weights)

  def update_predicted_danger_margin(self, lead, lead_obstacle, t_follow, comfort_brake, stop_distance):
    self.predicted_danger_margin = 1e3
    if lead.status:
      safe_distance = get_safe_obstacle_distance(self.x_sol[:,1], t_follow, comfort_brake, stop_distance)
      danger_margin = lead_obstacle - self.x_sol[:,0] - self.params[:,5] * safe_distance
      self.predicted_danger_margin = float(np.min(danger_margin[PRED_DANGER_IDXS]))

  def set_cur_state(self, v, a):
    v_prev = self.x0[1]
    self.x0[1] = v
    self.x0[2] = a
    if abs(v_prev - v) > 2.:  # probably only helps if v < v_prev
      for i in range(N+1):
        self.solver.set(i, 'x', self.x0)

  @staticmethod
  def extrapolate_lead(x_lead, v_lead, a_lead, a_lead_tau):
    a_lead_traj = a_lead * np.exp(-a_lead_tau * (T_IDXS**2)/2.)
    v_lead_traj = np.clip(v_lead + np.cumsum(T_DIFFS * a_lead_traj), 0.0, 1e8)
    x_lead_traj = x_lead + np.cumsum(T_DIFFS * v_lead_traj)
    lead_xv = np.column_stack((x_lead_traj, v_lead_traj))
    return lead_xv

  def process_lead(self, lead):
    v_ego = self.x0[1]
    if lead is not None and lead.status:
      x_lead = lead.dRel
      v_lead = lead.vLead
      a_lead = lead.aLeadK
      a_lead_tau = lead.aLeadTau
    else:
      # Fake a fast lead car, so mpc can keep running in the same mode
      x_lead = 50.0
      v_lead = v_ego + 10.0
      a_lead = 0.0
      a_lead_tau = LEAD_ACCEL_TAU

    # MPC will not converge if immediate crash is expected
    # Clip lead distance to what is still possible to brake for
    min_x_lead = ((v_ego + v_lead)/2) * (v_ego - v_lead) / (-ACCEL_MIN * 2)
    x_lead = np.clip(x_lead, min_x_lead, 1e8)
    v_lead = np.clip(v_lead, 0.0, 1e8)
    a_lead = np.clip(a_lead, -10., 5.)

    lead_xv = self.extrapolate_lead(x_lead, v_lead, a_lead, a_lead_tau)
    return lead_xv, v_lead

  def set_accel_limits(self, min_a, max_a):
    # TODO this sets a max accel limit, but the minimum limit is only for cruise decel
    # needs refactor
    self.cruise_min_a = min_a
    self.max_a = max_a

  def update(self, carrot, reset_state, radarstate, v_cruise, x, v, a, j,
             personality=log.LongitudinalPersonality.standard,
             prev_accel_constraint=True,
             jerk_factor=1.0,
             a_change_cost_starting=A_CHANGE_COST_STARTING,
             lead_accel_response_enabled=False,
             lead_gap_enabled=False,
             lead_track_frames=(0, 0),
             measured_a_ego=0.0,
             cutout_relief_enabled=False,
             tesla_stop_distance=None,
             rolling_relief=0.0, moving_lead_enabled=False):
    tesla_stop_active = (tesla_stop_distance is not None and not reset_state
                         and math.isfinite(tesla_stop_distance) and 0 <= tesla_stop_distance < 255)
    if tesla_stop_active:
      self.mode = 'acc'
    v_ego = self.x0[1]
    a_ego = self.x0[2]
    self.status = radarstate.leadOne.status or radarstate.leadTwo.status
    t_follow = carrot.get_T_FOLLOW(personality, v_ego, a_ego)
    stop_strength = getattr(carrot, 'stopGoStopStrength', DEFAULT_STRENGTH)
    close_brake = self.mode == 'acc' and getattr(carrot, 'stopGoAssist', 0) >= 1 and stop_strength > 0
    if not close_brake:
      self.close_extra = 0.0
    t_follow += self.close_extra
    jerk_factor = carrot.jerk_factor

    lead_xv_0, lead_v_0 = self.process_lead(radarstate.leadOne)
    lead_xv_1, lead_v_1 = self.process_lead(radarstate.leadTwo)

    mode = self.mode
    comfort_brake = carrot.comfort_brake
    stop_distance = carrot.stop_distance
    self.base_desired_distances = np.array([
      desired_follow_distance(v_ego, lead_v_0, comfort_brake, stop_distance, t_follow),
      desired_follow_distance(v_ego, lead_v_1, comfort_brake, stop_distance, t_follow),
    ])

    if mode == 'blended':
      stop_x = 1000.0
    else:
      v_cruise, stop_x = carrot.v_cruise, carrot.stop_dist
      mode = 'acc' if tesla_stop_active else carrot.mode

    # To estimate a safe distance from a moving lead, we calculate how much stopping
    # distance that lead needs as a minimum. We can add that to the current distance
    # and then treat that as a stopped car/obstacle at this new distance.
    lead_0_obstacle = lead_xv_0[:,0] + get_stopped_equivalence_factor(lead_xv_0[:,1])
    lead_1_obstacle = lead_xv_1[:,0] + get_stopped_equivalence_factor(lead_xv_1[:,1])

    self.params[:,0] = ACCEL_MIN if not reset_state else a_ego
    # negative accel constraint causes problems because negative speed is not allowed
    self.params[:,1] = max(0.0, self.max_a if not reset_state else a_ego)

    # Update in ACC mode or ACC/e2e blend
    if mode == 'acc':
      #self.params[:,5] = LEAD_DANGER_FACTOR
      # Fake an obstacle for cruise, this ensures smooth acceleration to set speed
      # when the leads are no factor.
      v_lower = v_ego + (T_IDXS * self.cruise_min_a * 1.05)
      # TODO does this make sense when max_a is negative?
      v_upper = v_ego + (T_IDXS * self.max_a * 1.05)
      v_cruise_clipped = np.clip(v_cruise * np.ones(N+1),
                                 v_lower,
                                 v_upper)
      cruise_obstacle = np.cumsum(T_DIFFS * v_cruise_clipped) + get_safe_obstacle_distance(v_cruise_clipped, t_follow, comfort_brake, stop_distance)

      adjust_dist = get_traffic_stop_distance_adjust(
        carrot.trafficStopDistanceAdjust,
        v_ego,
        getattr(carrot, "trafficStopModelLeadOffset", 0.0),
      )
      traffic_stop_obstacle = get_traffic_stop_obstacle_distance(stop_x, cruise_obstacle[0], adjust_dist)
      x2 = traffic_stop_obstacle * np.ones(N+1)

      lane_change = getattr(carrot, 'lane_change_gap', LaneChangeGapPlan())
      lead_0_follow_obstacle = lead_0_obstacle
      if cutout_relief_enabled and not reset_state:
        if lane_change.active:
          lead_0_follow_obstacle = lead_0_obstacle + lane_change.credit(
            radarstate.leadOne, T_IDXS, v_ego, self.max_a, t_follow, stop_distance, carrot.dynamicTFollowLC,
          )
        else:
          lead_0_follow_obstacle = lead_0_obstacle + cutout_obstacle_relief(
            radarstate.leadOne, v_ego, T_IDXS, t_follow, stop_distance,
          )
      x_obstacles = np.column_stack([lead_0_follow_obstacle, lead_1_obstacle, cruise_obstacle, x2])
      # Only currently selected leadOne/leadTwo may constrain braking.
      # Entry snapshots and lane-change credit guards never add obstacles.
      self.source = SOURCES[np.argmin(x_obstacles[0])]

      if v_cruise == 0 and self.source == 'cruise':
        self.params[:,0] = - carrot.autoNaviSpeedDecelRate
      #elif self.source in ['cruise', 'e2e']:
      #  self.params[:,0] = - COMFORT_BRAKE

      # These are not used in ACC mode
      x[:], v[:], a[:], j[:] = 0.0, 0.0, 0.0, 0.0

      #safe_distance = lead_0_obstacle[0] - get_safe_obstacle_distance(v_ego, comfort_brake, stop_distance)
      self.params[:,5] = LEAD_DANGER_FACTOR

    elif mode == 'blended':
      self.params[:,5] = 1.0

      x_obstacles = np.column_stack([lead_0_obstacle,
                                     lead_1_obstacle])
      cruise_target = T_IDXS * np.clip(v_cruise, v_ego - 2.0, 1e3) + x[0]
      xforward = ((v[1:] + v[:-1]) / 2) * (T_IDXS[1:] - T_IDXS[:-1])
      x = np.cumsum(np.insert(xforward, 0, x[0]))

      x_and_cruise = np.column_stack([x, cruise_target])
      x = np.min(x_and_cruise, axis=1)

      self.source = 'e2e' if x_and_cruise[1,0] < x_and_cruise[1,1] else 'cruise'

    else:
      raise NotImplementedError(f'Planner mode {self.mode} not recognized in planner update')

    if tesla_stop_active:
      # This is an ego stop endpoint, not a model endpoint or a measured lead.
      # Cancel the standstill gap in the solver's obstacle representation.
      obstacle = tesla_stop_distance + stop_distance
      x_obstacles = np.column_stack((x_obstacles, np.full(N+1, obstacle)))
      if np.argmin(x_obstacles[0]) == x_obstacles.shape[1] - 1:
        self.source = 'e2e'

    response_lead_index = 1 if self.source == 'lead1' else 0
    response_lead = (radarstate.leadOne, radarstate.leadTwo)[response_lead_index]
    response_gap_margin = (
      float(response_lead.dRel - self.base_desired_distances[response_lead_index])
      if response_lead.status else -1.0
    )
    response_track_stable = (
      len(lead_track_frames) > response_lead_index
      and lead_track_frames[response_lead_index] >= LEAD_ACCEL_MIN_TRACK_FRAMES
    )
    response_request = get_lead_accel_mpc_request(
      carrot.leadAccelResponse,
      enabled=(
        mode == 'acc'
        and lead_accel_response_enabled
        and response_track_stable
      ),
      source=self.source,
      lead_status=(
        response_lead.status
        and response_lead.radar
        and response_lead.radarTrackId >= 0
      ),
      a_lead=response_lead.aLeadK,
      a_ego=measured_a_ego,
      v_rel=response_lead.vRel,
      gap_margin=response_gap_margin,
      speed_error=v_cruise - v_ego,
    )
    response_request = self.lead_response_state.update(response_request, self.dt, response_lead.radarTrackId)
    self.lead_accel_response_active = response_request.active
    self.lead_accel_response_level = response_request.level if response_request.active else 0
    self.set_weights(
      prev_accel_constraint,
      personality=personality,
      jerk_factor=jerk_factor,
      a_change_cost_starting=a_change_cost_starting,
      a_change_cost_factor=min(response_request.a_change_cost_factor,
                               lead_close_brake.a_change_cost_factor(v_ego, radarstate.leadOne, A_CHANGE_COST, stop_strength))
                           if close_brake else response_request.a_change_cost_factor,
      jerk_cost_factor=response_request.jerk_cost_factor,
      obstacle_cost_factor=lead_close_brake.obstacle_cost_factor(self.close_extra) if close_brake else 1.0,
    )

    # Extra TF is a comfort preference, not a change to physical lead obstacles,
    # base TF, cruise/map targets or braking constraints. Level 5 bypasses the
    # opening-gap memory. Braking onset never adds a remembered distance.
    gap_v = np.maximum(0.0, self.x_sol[:,1] + v_ego - self.x_sol[0,1])
    gap_x = np.cumsum(T_DIFFS * np.concatenate(([gap_v[0]], (gap_v[1:] + gap_v[:-1]) * 0.5)))
    gap_safe_distance = get_safe_obstacle_distance(gap_v, t_follow, comfort_brake, stop_distance)
    if (moving_lead_enabled and mode == 'acc' and not reset_state and not tesla_stop_active
        and self.source == 'lead0' and response_track_stable and response_lead.status
        and response_lead.radar and response_lead.radarTrackId >= 0 and response_lead.vLead > 0.
        and math.isfinite(response_lead.vLead) and math.isfinite(response_lead.vRel) and response_lead.vRel < 0.
        and not getattr(carrot, 'lane_change_active', False) and not lane_change.active):
      # Never tighten a cruise, signal, secondary lead or relieved cutout
      # constraint when the limiting obstacle changes within the horizon.
      primary = (lead_0_follow_obstacle == lead_0_obstacle) & (lead_0_obstacle < np.min(x_obstacles[:,1:], axis=1))
      factors = moving_lead_danger_factors(lead_xv_0[:,1], gap_safe_distance, response_lead.vRel)
      self.params[primary,5] = factors[primary]
    self.lead_danger_factor = self.params[0,5]
    self.lead_gap_margins[:] = 0.0
    comfort_reliefs = np.zeros_like(self.lead_gap_margins)
    queue_trial = False
    for lead_index, (lead, lead_xv) in enumerate(((radarstate.leadOne, lead_xv_0), (radarstate.leadTwo, lead_xv_1))):
      eligible = (
        mode == 'acc' and lead_gap_enabled and not reset_state
        and not getattr(carrot, 'lane_change_active', False)
        and len(lead_track_frames) > lead_index and lead_track_frames[lead_index] >= LEAD_ACCEL_MIN_TRACK_FRAMES
        and lead.status and lead.radar
      )
      state = self.lead_gap_states[lead_index]
      physical_gaps = lead_xv[:,0] - gap_x
      desired_distances = desired_follow_distance(gap_v, lead_xv[:,1], comfort_brake, stop_distance, t_follow)
      state.update(level=carrot.leadAccelResponse, track_id=lead.radarTrackId, enabled=eligible, dt=self.dt,
                   ego_speed=v_ego, lead_speed=lead.vLead if eligible else 0.0, relative_speed=lead.vRel if eligible else 0.0,
                   distance=lead.dRel if eligible else 0.0, desired_distance=self.base_desired_distances[lead_index],
                   base_tf=t_follow, stop_distance=stop_distance)
      self.lead_gap_margins[:,lead_index] = state.margins(
        level=carrot.leadAccelResponse, times=T_IDXS, ego_speeds=gap_v, lead_speeds=lead_xv[:,1], base_tf=t_follow,
        lead_distances=physical_gaps, desired_distances=desired_distances, stop_distance=stop_distance)
      comfort = self.lead_comfort_states[lead_index]
      comfort.update(enabled=eligible, track_id=lead.radarTrackId, dt=self.dt,
                     distance=lead.dRel if eligible else 0.0,
                     relative_speed=lead.vRel if eligible else 0.0)
      danger = lead_xv[:,0] + get_stopped_equivalence_factor(lead_xv[:,1]) - gap_x - self.params[:,5] * gap_safe_distance
      relief = comfort.comfort_relief(dt=self.dt, enabled=eligible and self.lead_gap_margins[0,lead_index] <= 0.01,
                                     base_tf=t_follow, ego_speeds=gap_v, lead_speeds=lead_xv[:,1],
                                     lead_accel=lead.aLeadK if eligible else 0.0, physical_gaps=physical_gaps,
                                     danger_margins=danger, times=T_IDXS, stop_distance=stop_distance)
      if (lead_index == 0 and eligible and 0. < rolling_relief <= .5 and not tesla_stop_active
          and .1 < v_ego < 2.3 and .1 < lead.vLead <= 2.5 and lead.vRel >= -.45 and stop_distance >= 4.5 + rolling_relief
          and self.source in ('lead0', 'cruise') and carrot.leadAccelResponse == 5
          and not np.any(relief) and not radarstate.leadTwo.status and np.all(lead_0_follow_obstacle == lead_0_obstacle)):
        # Only shift the soft distance residual, never the obstacle or danger constraint.
        # Spend no more than the predicted reserve and fade out within three seconds.
        reserve = np.minimum(physical_gaps - stop_distance, danger - .5)
        if np.all(np.isfinite(reserve)) and np.min(reserve[T_IDXS <= 3.]) >= 0.:
          relief = np.minimum(rolling_relief, np.maximum(0., reserve)) * np.clip(3. - T_IDXS, 0., 1.)
          queue_trial = bool(np.any(relief))
      self.lead_gap_margins[:,lead_index] -= relief
      comfort_reliefs[:,lead_index] = relief
    # Display the current following reference, including comfort headroom and
    # any already-authorized cutout/lane-change relief. This does not select
    # control leads or modify solver obstacles.
    self.desired_distance = displayed_follow_distance(
      self.base_desired_distances, np.array([lead_0_obstacle[0], lead_1_obstacle[0]]),
      x_obstacles[0, :2], self.lead_gap_margins[0],
      (radarstate.leadOne.status, radarstate.leadTwo.status),
    )
    self.yref[:,0] = braking_gap_reference(x_obstacles, self.lead_gap_margins, gap_v)
    self.yref[:,1] = x
    self.yref[:,2] = v
    self.yref[:,3] = a
    self.yref[:,5] = j
    for i in range(N):
      self.solver.set(i, "yref", self.yref[i])
    self.solver.set(N, "yref", self.yref[N][:COST_E_DIM])

    self.params[:,2] = np.min(x_obstacles, axis=1)
    self.params[:,3] = np.copy(self.prev_a)
    self.params[:,4] = t_follow
    self.params[:,6] = comfort_brake
    self.params[:,7] = stop_distance

    self.t_follow = t_follow
    if close_brake:
      request = (0.0 if getattr(carrot, 'lane_change_active', False) else
                 lead_close_brake.tf_extra_request(v_ego, radarstate.leadOne, self.base_desired_distances[0], stop_strength))
      self.close_extra = lead_close_brake.ramp_extra(self.close_extra, request, self.dt)

    self.run()
    if np.any(comfort_reliefs) and self.solution_status == 0:
      # The previous trajectory only admits a trial. Validate the resulting
      # trajectory too, and resolve once without slack if it spends the reserve.
      safe = get_safe_obstacle_distance(self.x_sol[:,1], t_follow, comfort_brake, stop_distance)
      if queue_trial:
        near = T_IDXS <= 3.
        gap = lead_xv_0[:,0] - self.x_sol[:,0]
        margin = lead_0_obstacle - self.x_sol[:,0] - self.params[:,5] * safe
        reserve_ok = (np.all(np.isfinite(gap)) and np.all(np.isfinite(margin))
                      and np.min(gap[near]) >= stop_distance and np.min(margin[near]) >= .5)
      else:
        reserve_ok = all(
          not np.any(comfort_reliefs[:, i]) or comfort_path_has_reserve(
            self.x_sol[:,1], lead_xv[:,0] - self.x_sol[:,0],
            obstacle - self.x_sol[:,0] - self.params[:,5] * safe, T_IDXS, stop_distance)
          for i, (lead_xv, obstacle) in enumerate(((lead_xv_0, lead_0_obstacle), (lead_xv_1, lead_1_obstacle)))
        )
      if not reserve_ok:
        self.lead_gap_margins += comfort_reliefs
        for state in self.lead_comfort_states:
          state.relief = 0.0
        self.yref[:,0] = braking_gap_reference(x_obstacles, self.lead_gap_margins, gap_v)
        for i in range(N):
          self.solver.set(i, "yref", self.yref[i])
        self.solver.set(N, "yref", self.yref[N][:COST_E_DIM])
        self.desired_distance = displayed_follow_distance(
          self.base_desired_distances, np.array([lead_0_obstacle[0], lead_1_obstacle[0]]),
          x_obstacles[0, :2], self.lead_gap_margins[0], (radarstate.leadOne.status, radarstate.leadTwo.status))
        trial_times = (self.solve_time, self.time_qp_solution, self.time_linearization, self.time_integrator)
        self.run()
        self.solve_time += trial_times[0]
        self.time_qp_solution += trial_times[1]
        self.time_linearization += trial_times[2]
        self.time_integrator += trial_times[3]
    if mode == 'acc':
      self.update_predicted_danger_margin(radarstate.leadOne, lead_0_obstacle, t_follow, comfort_brake, stop_distance)

    if (np.any(lead_xv_0[FCW_IDXS,0] - self.x_sol[FCW_IDXS,0] < CRASH_DISTANCE) and
            radarstate.leadOne.modelProb > 0.9):
      self.crash_cnt += 1
    else:
      self.crash_cnt = 0

    # Check if it got within lead comfort range
    # TODO This should be done cleaner
    if self.mode == 'blended':
      if any((lead_0_obstacle - get_safe_obstacle_distance(self.x_sol[:,1], t_follow, comfort_brake, stop_distance))- self.x_sol[:,0] < 0.0):
        self.source = 'lead0'
      if any((lead_1_obstacle - get_safe_obstacle_distance(self.x_sol[:,1], t_follow, comfort_brake, stop_distance))- self.x_sol[:,0] < 0.0) and \
         (lead_1_obstacle[0] - lead_0_obstacle[0]):
        self.source = 'lead1'

  def run(self):
    # t0 = time.monotonic()
    # reset = 0
    for i in range(N+1):
      self.solver.set(i, 'p', self.params[i])
    self.solver.constraints_set(0, "lbx", self.x0)
    self.solver.constraints_set(0, "ubx", self.x0)

    self.solution_status = self.solver.solve()
    self.solve_time = float(self.solver.get_stats('time_tot')[0])
    self.time_qp_solution = float(self.solver.get_stats('time_qp')[0])
    self.time_linearization = float(self.solver.get_stats('time_lin')[0])
    self.time_integrator = float(self.solver.get_stats('time_sim')[0])

    # qp_iter = self.solver.get_stats('statistics')[-1][-1] # SQP_RTI specific
    # print(f"long_mpc timings: tot {self.solve_time:.2e}, qp {self.time_qp_solution:.2e}, lin {self.time_linearization:.2e}, \
    # integrator {self.time_integrator:.2e}, qp_iter {qp_iter}")
    # res = self.solver.get_residuals()
    # print(f"long_mpc residuals: {res[0]:.2e}, {res[1]:.2e}, {res[2]:.2e}, {res[3]:.2e}")
    # self.solver.print_statistics()

    for i in range(N+1):
      self.x_sol[i] = self.solver.get(i, 'x')
    for i in range(N):
      self.u_sol[i] = self.solver.get(i, 'u')

    self.v_solution = self.x_sol[:,1]
    self.a_solution = self.x_sol[:,2]
    self.j_solution = self.u_sol[:,0]

    self.prev_a = np.interp(T_IDXS + self.dt, T_IDXS, self.a_solution)

    t = time.monotonic()
    if self.solution_status != 0:
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning(f"Long mpc reset, solution_status: {self.solution_status}")
      self.reset()
      # reset = 1
    # print(f"long_mpc timings: total internal {self.solve_time:.2e}, external: {(time.monotonic() - t0):.2e} qp {self.time_qp_solution:.2e}, \
    # lin {self.time_linearization:.2e} qp_iter {qp_iter}, reset {reset}")


if __name__ == "__main__":
  ocp = gen_long_ocp()
  AcadosOcpSolver.generate(ocp, json_file=JSON_FILE)
  # AcadosOcpSolver.build(ocp.code_export_directory, with_cython=True)
