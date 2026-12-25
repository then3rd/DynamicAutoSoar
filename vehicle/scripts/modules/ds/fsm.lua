-- ds/fsm.lua: dynamic-soaring state machine. Pure Lua: the vehicle glue (ds_soar.lua) or the simulator
-- feeds it a sensor snapshot each cycle and applies the returned rate commands.
--
-- States: STANDBY -> ENTRY -> LOOP -> EXIT -> STANDBY, with ABORT (pull up) from any active state.
-- EXIT trades the excess speed for height and hands over in a steady glide. DS switch to MID asks for it.
-- Pilot override (DS switch low, stick input, base mode change) releases immediately from any state.
--
-- Input snapshot `s` fields:
--   t (s), p, v (NED m, m/s, rel. EKF origin), q (body->NED quat), f_body (specific force, body m/s^2),
--   tas (m/s), ekf_ok, gps_ok, rc_ok, mode_ok, fence_ok, overrun (bools), sw (0 low,1 mid,2 high),
--   stick (bool: pilot stick deflection), wx = {W=, dir_from=, age=} or nil (ignored unless WX_USE > 0),
--   dirn (optional: direction switch, 1, -1 or 0 like DIRN, which it overrides; only read at engagement)
-- Output: { engage=bool, p=, q=, r= (deg/s), state=, reason=, log={...} }

local g3 = require("ds/geom")
local gd = require("ds/guidance")
local plan = require("ds/plan")

local M = {}
M.__index = M

M.STANDBY, M.ENTRY, M.LOOP, M.EXIT, M.ABORT = 0, 1, 2, 3, 4
M.NAMES = { [0] = "STANDBY", "ENTRY", "LOOP", "EXIT", "ABORT" }

M.DEFAULTS = {
  MODE = 2, VC = 16, LDMAX = 20, NMAX = 6, NPLAN = 4, DERATE = 0.8, NEXIT = 4, RMIN = 20, RMAX = 90, RSTEP = 0.1, AZSTEP = 5,
  TILT = 30, ZOFS = 1.0, XOFS = 0, XMARG = 15,
  DIRN = 1, -- seen from above: 1 clockwise, -1 counter-clockwise, 0 whichever suits the motion at engagement
  WMIN = 5, WMAX = 25, WK = 1.0, WX_TMO = 5, WX_GRACE = 10, DIR_MAX = 30,
  VMIN_X = 14, VNE = 75, VMAX = 65, HMARG = 6, TPRED = 0.6, EMARG = 4, EDROP = 2, NEGLOOPS = 3,
  APP = 0.8, CAPL = 12, TAU = 0.35, ROLL_TC = 0.25, KN = 3, LIFTMIN = 0.3,
  UNL_T = 0.2, -- ease off this long (s) before the point where the last loop's gust load peaked; 0 = off
  WX_USE = 0, -- 0: fly on onboard sensors only; 1: require and use the ground-station wind
  MAXLOOPS = 0, ECAP = 0.25, EPATH = 0.6, CAPT_TMO = 15, EXIT_H = 12, EXIT_T = 8, ABORT_T = 2,
  EXIT_V = 1.4, EXIT_HMAX = 60, EXIT_TMO = 20,
}

local G = gd.G
local UP = { x = 0, y = 0, z = -1 }

function M.new(params, site)
  local self = setmetatable({}, M)
  self.P = {}
  for k, v in pairs(M.DEFAULTS) do self.P[k] = v end
  for k, v in pairs(params or {}) do self.P[k] = v end
  self.site = site
  self.state = M.STANDBY
  self.latched = false -- DS switch must leave HIGH before another engagement
  self:reset_loop_stats()
  return self
end

function M:reset_loop_stats()
  self.loops, self.prev_th, self.e_hist, self.zadj = 0, nil, {}, 0
  self.vsum, self.vn, self.npk, self.v_loop = 0, 0, 0, nil
  self.cap_t, self.last_wx_ok, self.steady_t, self.finish, self.quick = nil, nil, nil, nil, false
  self.dn, self.dn_th, self.gust, self.nplan = 0, nil, nil, self.P.NPLAN
end

function M:set_params(params)
  for k, v in pairs(params) do self.P[k] = v end
end

-- station wind usable for planning: fresh and in range (applies the station calibration factor WK).
-- With WX_USE = 0 it is always ok and the returned wind is nil.
function M:wind_status(wx)
  local P = self.P
  if P.WX_USE <= 0 then return true end
  if not wx then return false, "no wind" end
  if wx.age > P.WX_TMO then return false, "wind stale" end
  local W = wx.W * P.WK
  if W < P.WMIN then return false, "wind low" end
  if W > P.WMAX then return false, "wind high" end
  return true, nil, W
end

-- New loop plan. Sized for the airspeed the present energy gives at the loop centre height, or the last
-- loop's mean if higher. The first loop has no history, so it is also sized for the airspeed DS is likely to
-- reach: from the station wind W if used, else 2.7 Vc (typical over 7-17 m/s wind in simulation).
function M:replan(s, h_r, W, prev)
  local P = self.P
  local v = math.sqrt(s.tas ^ 2 + 2 * G * math.max(h_r - (prev and prev.h_c or P.ZOFS), 0))
  if prev then v = math.max(v, self.v_loop) elseif not W then v = math.max(v, 2.7 * P.VC) end
  -- g peaks over the limit: widen the loop (down to a 3 g plan), and tighten it again once they are gone
  if prev then
    local npk, was = self.last_loop.npk, self.nplan
    if npk > P.NMAX + 1 then self.nplan = math.max(was - 0.5, math.min(3, P.NPLAN))
    elseif npk < P.NMAX then self.nplan = math.min(was + 0.25, P.NPLAN) end
    -- a wider loop settles at a lower airspeed: start the energy trend over, it is not a dying loop
    if self.nplan < was then self.e_hist = {} end
  end
  if W then v = math.max(v, plan.v_expected(W, P.VC, P.LDMAX, P.NPLAN, P.DERATE)) end
  self.L = plan.make(P, self.site, W and s.wx.dir_from, v, prev, self.zadj, self.nplan, self.dirn)
end

function M:readiness(s)
  local P = self.P
  local ok, why, W = self:wind_status(s.wx)
  if not ok then return false, why end
  if not s.ekf_ok then return false, "ekf" end
  if not s.gps_ok then return false, "gps" end
  if not s.rc_ok then return false, "rc" end
  if not s.mode_ok then return false, "mode" end
  if not s.fence_ok then return false, "fence" end
  if s.tas < 1.3 * self.P.VC then return false, "slow" end
  local clr, s_r, h = self.site:clearance(s.p)
  if clr < 2 * self.P.HMARG or h < self.P.ZOFS then return false, "low" end
  -- too far upwind to arrive with flying speed: the reach grows with energy, and turning round costs some of
  -- it (fitted to simulated entries at 8-14 m/s wind)
  local lee, v = self.site.lee, g3.unit({ x = s.v.x, y = s.v.y, z = 0 })
  local away = math.max(-(v.x * lee.x + v.y * lee.y), 0)
  if -s_r > 2.4 * P.VC ^ 2 / G * ((s.tas / P.VC) ^ 2 - 0.7 - away) + h then return false, "far" end
  -- too high and fast: the first loop would be far wider than the wind can sustain
  local function radius(tas) return gd.plan_radius(tas, P.VC, P.NPLAN, P.RMIN, math.huge) end
  local v_ds = math.max(2.7 * P.VC, W and plan.v_expected(W, P.VC, P.LDMAX, P.NPLAN, P.DERATE) or 0)
  if radius(math.sqrt(s.tas ^ 2 + 2 * G * (h - P.ZOFS))) > 1.85 * radius(v_ds) then return false, "high" end
  return true, nil
end

function M:goto_state(st, reason)
  if st ~= self.state then
    self.state, self.t_state, self.reason = st, self.t, reason
  end
end

-- path guidance: desired acceleration and load limit to fly the loop
function M:follow_loop(L, s, pr)
  local P = self.P
  -- capture length grows with speed to keep the path loop damped (ratio 0.7) against TAU
  local k = { app = P.APP, L = math.max(P.CAPL, 2 * P.APP * P.TAU * s.tas), tau = P.TAU }
  local nlim = P.NMAX
  -- the shear crossing hits at the same place every loop, too fast to react to: make room for it
  if self.gust and P.UNL_T > 0 then
    local ahead = g3.wrap_pi(self.gust.th - pr.th) * L.R / math.max(pr.v_t, 1)
    if ahead > -0.05 and ahead < P.UNL_T then nlim = g3.clamp(P.NMAX - self.gust.dn, 0.5, P.NMAX) end
  end
  return gd.path_accel(L, pr, s.v, k), nlim
end

-- EXIT guidance: into the wind, climbing in proportion to the excess airspeed, so that the climb fades out as
-- the speed reaches EXIT_V * VC. It works on the air velocity: upwind the ground speed can be close to zero.
-- Returns the desired acceleration, the load limit, and whether the aircraft is level and
-- whether it is at that speed.
function M:slow_down(s, h_r, clr, hmax)
  local P = self.P
  local vmin = 1.15 * P.VMIN_X
  local v_t = math.max(P.EXIT_V * P.VC, vmin)
  -- below EXIT_H height comes first: climb on down to vmin. Above it, dive a little if too slow.
  local climb = 0.7 * (1 - ((h_r < P.EXIT_H and vmin or v_t) / math.max(s.tas, 1)) ^ 2)
  -- level off smoothly at hmax and, in the dive, at EXIT_H
  local d = 1.5 * math.max(s.tas, 1)
  climb = g3.clamp(climb, -g3.clamp((h_r - P.EXIT_H) / d, 0, math.rad(10)),
    g3.clamp((hmax - h_r) / d, 0, math.rad(35)))

  local va_hat = s.va_hat or g3.q_rotate(s.q, { x = 1, y = 0, z = 0 })
  local hdg = g3.unit({ x = va_hat.x, y = va_hat.y, z = 0 })
  local to = g3.scale(self.L.xw, -1)
  -- heading downwind: keep turning the way the loop does
  if g3.dot(hdg, to) < -0.7 then
    local n = self.L.n
    to = g3.unit({ x = -n.z * hdg.y, y = n.z * hdg.x, z = 0 })
  end
  local dir = g3.add(g3.scale(to, math.cos(climb)), g3.scale(UP, math.sin(climb)))
  local a_des = g3.scale(g3.sub(dir, va_hat), s.tas / (P.TAU * 2))

  local wing = g3.q_rotate(s.q, { x = 0, y = 1, z = 0 })
  local level = math.abs(s.v.z) < 0.2 * s.tas and math.abs(wing.z) < 0.17 and clr > 2 * P.HMARG and h_r > P.ZOFS
  return a_des, math.min(P.NEXIT, 2 * (s.tas / P.VMIN_X) ^ 2), level, s.tas > vmin and s.tas < v_t + 2
end

-- commands for a desired acceleration with load limit nlim
function M:fly_accel(s, a_des, nlim)
  -- air-velocity direction: body x axis (off by alpha/beta only). The EKF wind estimate lags far
  -- too much across a shear layer to be used here. A sim may pass s.va_hat for comparison.
  local va_hat = s.va_hat or g3.q_rotate(s.q, { x = 1, y = 0, z = 0 })
  local fl = gd.lift_for_accel(a_des, va_hat)
  local P = self.P
  local p, q, r, phi_e, along = gd.rates_for_lift(fl, { q = s.q, tas = s.tas, f_body = s.f_body },
    { roll_tc = P.ROLL_TC, kn = P.KN, nmax = nlim, lift_min = P.LIFTMIN })
  return p, q, r, phi_e, along
end

function M:update(s)
  local P = self.P
  self.t = s.t
  self.t_state = self.t_state or s.t
  local out = { engage = false, p = 0, q = 0, r = 0 }
  local log = {}
  out.log = log

  -- latch: after an exit/override, require the DS switch to leave HIGH before re-engaging
  if s.sw < 2 then self.latched = false end

  -- pilot override from any active state: immediate release, no manoeuvre
  if self.state ~= M.STANDBY and (s.sw == 0 or s.stick or not s.mode_ok or P.MODE == 0) then
    self:goto_state(M.STANDBY, s.stick and "stick" or (s.mode_ok and "switch" or "mode"))
    self.latched = true
  end

  local clr, s_r, h_r = self.site:clearance(s.p)
  local ppred = g3.axpy(s.p, P.TPRED, s.v)
  local clr_pred = self.site:clearance(ppred)
  log.clr, log.h = math.min(clr, clr_pred), h_r

  -- --- STANDBY --------------------------------------------------------
  if self.state == M.STANDBY then
    local ready, why = self:readiness(s)
    self.ready, self.why = ready, why
    if s.sw == 2 and not self.latched then
      if ready then
        self:reset_loop_stats()
        local _, _, W = self:wind_status(s.wx)
        self.dirn = s.dirn or P.DIRN -- held until the next engagement
        self:replan(s, h_r, W)
        if self.dirn == 0 then
          -- both directions fly the same circle: take the one the aircraft is already moving along
          self.dirn = gd.project(self.L, s.p, s.v).v_t >= 0 and 1 or -1
          self:replan(s, h_r, W)
        end
        self:goto_state(M.ENTRY, "engage")
      else
        self.latched = true
        self.reason = "not ready: " .. tostring(why)
      end
    end
    out.state, out.reason = self.state, self.reason
    if self.state == M.STANDBY then return out end
  end

  -- --- safety checks for active states --------------------------------
  local wx_ok, wx_why, W = self:wind_status(s.wx)
  if wx_ok then self.last_wx_ok = s.t end
  if self.state ~= M.ABORT then
    if clr_pred < P.HMARG or clr < P.HMARG then
      self:goto_state(M.ABORT, "terrain")
    end
  end
  if self.state == M.ENTRY or self.state == M.LOOP then
    local why
    if s.tas < P.VMIN_X then why = "slow"
    elseif s.tas > P.VNE then why = "vne"
    elseif not s.ekf_ok then why = "ekf"
    elseif not s.gps_ok then why = "gps"
    elseif not s.rc_ok then why = "rc"
    elseif not s.fence_ok then why = "fence"
    elseif s.overrun then why = "overrun"
    elseif not wx_ok and (s.t - (self.last_wx_ok or s.t)) > P.WX_GRACE then why = wx_why
    elseif (s.tas * s.tas / (2 * G)) * 0.7 + h_r < P.EMARG then why = "energy reserve"
    elseif s.sw == 1 then why = "pilot"
    end
    if why then self:goto_state(M.EXIT, why) end
  end

  -- --- active guidance -------------------------------------------------
  local a_des, nlim
  local L = self.L
  local pr = gd.project(L, s.p, s.v)
  log.th, log.er, log.en, log.R = pr.th, pr.e_r, pr.e_n, L.R

  if self.state == M.ENTRY or self.state == M.LOOP then
    if self.state == M.ENTRY then
      if math.abs(pr.e_r) < P.ECAP * L.R and math.abs(pr.e_n) < P.ECAP * L.R then
        self.cap_t = self.cap_t or s.t
        if s.t - self.cap_t > 1.0 then
          self:goto_state(M.LOOP, "captured")
          self.prev_th = pr.th
        end
      else
        self.cap_t = nil
      end
      if s.t - self.t_state > P.CAPT_TMO then self:goto_state(M.EXIT, "capture timeout") end
    else
      self:loop_bookkeeping(s, pr, h_r, wx_ok, W)
      if math.abs(pr.e_r) > P.EPATH * L.R or math.abs(pr.e_n) > P.EPATH * L.R then
        self:goto_state(M.EXIT, "path error")
      end
    end
    a_des, nlim = self:follow_loop(L, s, pr)
  end

  if self.state == M.ABORT then
    self.finish = false -- the loop led here: do not go back to it
    a_des, nlim = g3.scale(UP, 0.8 * P.NMAX * G), P.NMAX
    if (s.t - self.t_state > P.ABORT_T) or (s.v.z < -3 and clr > P.HMARG and clr_pred > P.HMARG) then
      self:goto_state(M.EXIT, self.reason)
    end
  end

  if self.state == M.EXIT then
    -- not healthy: no time to slow down
    if not (s.ekf_ok and s.gps_ok and s.rc_ok and s.fence_ok) or s.overrun then self.quick = true end
    -- then only climb a little and level off
    local level, slow
    a_des, nlim, level, slow = self:slow_down(s, h_r, math.min(clr, clr_pred), self.quick and 2 * P.EXIT_H or P.EXIT_HMAX)
    -- on the downwind half of the loop: fly the rest of it, it leads out of the lee and gains energy. Turning
    -- there instead can come close to the hill.
    local down = g3.dot(pr.that, L.xw)
    if self.finish == nil then self.finish = down > 0.3 end
    self.finish = self.finish and down > 0 and math.max(math.abs(pr.e_r), math.abs(pr.e_n)) < P.EPATH * L.R
    if self.finish then a_des, nlim = self:follow_loop(L, s, pr) end
    local upwind = g3.dot(s.v, L.xw) < -0.3 * g3.norm(s.v) -- away from the hill, not along it
    local steady = level and not self.finish and (slow or self.quick and upwind)
    self.steady_t = steady and (self.steady_t or s.t) or nil
    local done = steady and s.t - self.steady_t >= (self.quick and 0 or 1.0)
    local tmo = self.quick and P.EXIT_T or P.EXIT_TMO
    if done or s.t - self.t_state > tmo then
      self:goto_state(M.STANDBY, self.reason)
      self.latched = true
      out.state, out.reason = self.state, self.reason
      return out
    end
  end

  if self.state == M.STANDBY then
    out.state, out.reason = self.state, self.reason
    return out
  end

  local p, q, r, phi_e, along = self:fly_accel(s, a_des, nlim)
  out.engage = true
  self.ncmd = along / G
  out.p, out.q, out.r = math.deg(p), math.deg(q), math.deg(r)
  out.state, out.reason = self.state, self.reason
  log.ncmd, log.nmeas, log.phie = along / G, -s.f_body.z / G, phi_e
  return out
end

-- per-loop statistics, energy trend and re-planning at the top of the loop
function M:loop_bookkeeping(s, pr, h_r, wx_ok, W)
  local P = self.P
  self.vsum, self.vn = self.vsum + s.tas, self.vn + 1
  local n = -s.f_body.z / G
  if n > self.npk then self.npk = n end
  local dn = n - (self.ncmd or n) -- load the wind added to the commanded one
  if dn > self.dn then self.dn, self.dn_th = dn, pr.th end
  local prev = self.prev_th or pr.th
  self.prev_th = pr.th
  -- top of loop: th crosses pi/2 -> re-plan
  if prev < math.pi / 2 and pr.th >= math.pi / 2 and self.v_loop and wx_ok then
    if self.v_loop > P.VMAX then
      self.zadj = self.zadj + 1.0
    else
      self.zadj = math.max(self.zadj - 0.5, 0)
    end
    self:replan(s, h_r, W, self.L)
  end
  -- loop wrap at th = 0 (climbing upwind crossing)
  if prev > 1.5 * math.pi and pr.th < 0.5 * math.pi then
    self.loops = self.loops + 1
    self.v_loop = self.vsum / math.max(self.vn, 1)
    local e = s.tas * s.tas / (2 * G) + h_r
    table.insert(self.e_hist, e)
    self.last_loop = { n = self.loops, v = self.v_loop, e = e, npk = self.npk, R = self.L.R }
    self.gust = self.dn_th and { th = self.dn_th, dn = self.dn }
    self.vsum, self.vn, self.npk, self.dn, self.dn_th = 0, 0, 0, 0, nil
    local k = #self.e_hist
    if k > P.NEGLOOPS then
      local falling = true
      for i = k - P.NEGLOOPS + 1, k do
        if self.e_hist[i] > self.e_hist[i - 1] - P.EDROP then falling = false end
      end
      if falling then self:goto_state(M.EXIT, "energy falling") end
    end
    if P.MAXLOOPS > 0 and self.loops >= P.MAXLOOPS then self:goto_state(M.EXIT, "max loops") end
    if not wx_ok then self:goto_state(M.EXIT, "wind") end
  end
end

return M
