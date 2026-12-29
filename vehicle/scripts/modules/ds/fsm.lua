-- ds/fsm.lua: dynamic-soaring state machine. Pure Lua: the vehicle glue (ds_soar.lua) or the simulator
-- feeds it a sensor snapshot each cycle and applies the returned rate commands.
--
-- States: STANDBY -> ENTRY -> LOOP -> EXIT -> STANDBY, with ABORT (pull up) from any active state.
-- RIDGE soars the windward side, SEEK does the same while looking for a DS entry, LAND loses height by the
-- landing point and holds there (ds/ridge.lua).
-- The switches say what to fly: main MID RIDGE, main HIGH DS (SEEK until it is ready, and again when the loop ends,
-- unless for a STOP reason or after MAX_TRIES failed entries in a row), LAND on LAND. From the loop, EXIT comes
-- first: it trades the excess speed for height. It leads to RIDGE, SEEK or LAND, or with RIDGE = 0 to STANDBY, and a health fault always
-- to STANDBY.
-- Pilot override (main switch low, stick input, base mode change) releases immediately from any state.
--
-- Input snapshot `s` fields:
--   t (s), p, v (NED m, m/s, rel. EKF origin), q (body->NED quat), f_body (specific force, body m/s^2),
--   tas (m/s), ekf_ok, gps_ok, rc_ok, mode_ok, fence_ok, overrun (bools), sw (0 low,1 mid,2 high),
--   land (bool: LAND switch),
--   stick (bool: pilot stick deflection), wx = {W=, dir_from=, age=} or nil (ignored unless WX_USE > 0),
--   dirn (optional: direction switch, 1, -1 or 0 like DIRN, which it overrides; only read at engagement)
-- Output: { engage=bool, p=, q=, r= (deg/s), state=, reason=, log={...} }

local g3 = require("ds/geom")
local gd = require("ds/guidance")
local plan = require("ds/plan")
local ridge = require("ds/ridge")

local M = {}
M.__index = M

M.STANDBY, M.ENTRY, M.LOOP, M.EXIT, M.ABORT, M.RIDGE, M.LAND, M.SEEK = 0, 1, 2, 3, 4, 5, 6, 7
M.NAMES = { [0] = "STANDBY", "ENTRY", "LOOP", "EXIT", "ABORT", "RIDGE", "LAND", "SEEK" }
local SOARING = { [M.RIDGE] = true, [M.LAND] = true, [M.SEEK] = true }

local MAX_TRIES = 3 -- failed DS entries in a row before the main switch must leave HIGH
local RETRY = { slow = true, ["capture timeout"] = true, ["path error"] = true, ["energy reserve"] = true }
local STOP = { terrain = true, vne = true, ["max loops"] = true } -- no more DS until the main switch leaves HIGH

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
  RIDGE = 1, RDG_H = 40, RDG_S = 15, RDG_LEG = 140, LAND_H = 15,
}

local PENETRATE = 8 -- m/s: exit airspeed over the headwind behind the crest, less upwind of it
local HANG = 6 -- m/s: end the loop if pointing upwind with less airspeed over the headwind than this

local G = gd.G
local UP = { x = 0, y = 0, z = -1 }

function M.new(params, site)
  local self = setmetatable({}, M)
  self.P = {}
  for k, v in pairs(M.DEFAULTS) do self.P[k] = v end
  for k, v in pairs(params or {}) do self.P[k] = v end
  self.site = site
  self.state = M.STANDBY
  self.tries = 0 -- DS entries that failed in a row
  self.head = 0 -- see track_wind
  self.latched = false -- main switch must go LOW (with RIDGE = 0: leave HIGH) before another engagement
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

-- Wind over the crest towards the lee (m/s), from ground speed minus airspeed: self.head. It holds the peak and forgets it
-- slowly, because the air below the layer is calm and says nothing about the way out. Not in hard turns, where the
-- nose is too far off the airflow.
function M:track_wind(s)
  local dt = math.min(self.t_wind and s.t - self.t_wind or 0, 1)
  self.t_wind = s.t
  if -s.f_body.z > 2 * G then return end
  local va_hat = s.va_hat or g3.q_rotate(s.q, { x = 1, y = 0, z = 0 })
  local w = g3.dot(s.v, self.site.lee) - s.tas * g3.dot(va_hat, self.site.lee)
  self.w_now = (self.w_now or w) + math.min(dt / 0.5, 1) * (w - (self.w_now or w))
  self.head = math.max(self.w_now, self.head * (1 - dt / 30), 0)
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

-- what the switches ask for: "DS", "RIDGE", "LAND" or nil
function M:wanted(s)
  if s.sw == 0 then return nil end
  if s.land and self.site.land then return "LAND" end
  if s.sw == 2 then return "DS" end
  return self.P.RIDGE > 0 and "RIDGE" or nil
end

local function health(s)
  return not s.ekf_ok and "ekf" or not s.gps_ok and "gps" or not s.rc_ok and "rc" or not s.fence_ok and "fence"
    or s.overrun and "overrun" or nil
end

-- RIDGE, SEEK and LAND
function M:ridge_readiness(s, land)
  local P, site = self.P, self.site
  local why = health(s)
  if why then return false, why end
  if not s.mode_ok then return false, "mode" end
  if site.profile[1][1] > -P.RDG_S - 20 then return false, "no windward profile" end
  if s.tas < 1.1 * P.VC then return false, "slow" end
  local clr, s_r, h = site:clearance(s.p)
  local h_min = land and ridge.land_height(P, site) - P.LAND_H / 2 or 0
  if clr < 1.5 * P.HMARG or h < h_min + 2 then return false, "low" end
  if s_r > math.min(h, 30) then return false, "lee" end
  return true
end

-- RIDGE, or SEEK while the switches ask for DS
function M:ridge_state(want) return want == "DS" and not self.ds_done and M.SEEK or M.RIDGE end

function M:start_ridge(st, s, reason)
  local _, _, h = self.site:clearance(s.p)
  -- give up below this height. LAND off can come from a hold below the crest: allow for climbing back from there.
  self.h_min = st == M.LAND and ridge.land_height(self.P, self.site) - self.P.LAND_H / 2 or math.min(0, h - 10)
  if not SOARING[self.state] then self.rdg = ridge.new(self.site) end
  self.leaving = nil
  self:goto_state(st == M.RIDGE and self:ridge_state(self:wanted(s)) or st, reason)
end

function M:start_ds(s, h_r)
  local P = self.P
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
end

-- Is this the moment to engage? Turning round in the lee when slow can hit the hill, so do not start against the way
-- the loop turns unless fast. When already soaring, also wait for some energy, and for the
-- crest point (where the loop is). With more speed and height the heading there does not matter: the entry corrects it
-- (simulated from random states at 8-14 m/s wind).
function M:ds_moment(s)
  local P, site = self.P, self.site
  local ready, why = self:readiness(s)
  if ready then
    local _, h, c = site:to_ridge(s.p)
    local v_a = g3.dot(s.v, site.along)
    if (s.dirn or P.DIRN) * v_a > 0.3 * s.tas and s.tas < 2.1 * P.VC then -- nearly upwind is fine either way
      ready, why = false, "direction"
    elseif SOARING[self.state] then
      if h < 4 or s.tas < 1.4 * P.VC then
        ready, why = false, "low energy"
      elseif math.abs(c) > 25
        or (h < 10 or s.tas < 1.6 * P.VC) and math.abs(g3.dot(s.v, site.lee)) > 0.2 * math.abs(v_a) then
        ready, why = false, "position"
      end
    end
  end
  self.ready, self.why = ready, why
  return ready, why
end

-- RIDGE, SEEK and LAND: transitions, then the desired acceleration and load limit (nil once the state is another one)
function M:soar(s, clr, h_r)
  local P = self.P
  local want = self:wanted(s)
  if not self.leaving then
    if self.state ~= M.LAND then self:goto_state(self:ridge_state(want), "main switch") end
    local why = health(s) or clr < P.HMARG and "terrain" or h_r < self.h_min and "low"
    if why then
      self.leaving, self.reason = s.t, why
    elseif want == "LAND" then
      if self.state ~= M.LAND then self:start_ridge(M.LAND, s, "land switch") end
    elseif self.state == M.LAND then
      if P.RIDGE > 0 then
        self:start_ridge(M.RIDGE, s, "land switch off")
      else
        self:goto_state(M.STANDBY, "land switch off")
        self.latched = true
      end
    elseif self.state == M.SEEK then
      local go, wait = self:ds_moment(s)
      if go then
        self:start_ds(s, h_r)
      elseif not self.t_wait or s.t - self.t_wait > 10 then -- not every flicker of the reason
        self.t_wait, self.reason = s.t, "waiting for DS: " .. wait
      end
    end
  end
  if want ~= "DS" then self.t_wait = nil end
  if not SOARING[self.state] then return end

  local mode = self.leaving and "leave" or self.state == M.LAND and "land" or self.state == M.SEEK and "ds" or "ridge"
  local a_des, nlim, level = self.rdg:guide(P, s, mode, s.dirn or P.DIRN)
  if self.state == M.LAND and not self.leaving then
    if self.rdg.holding then self.reason = "holding: take over" end
  elseif self.leaving and (level and s.t > self.leaving or s.t - self.leaving > P.EXIT_T) then
    self:goto_state(M.STANDBY, self.reason)
    self.latched = true
    return
  end
  return a_des, nlim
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
-- whether it is at that speed and past the crest.
function M:slow_down(s, h_r, s_r, clr, hmax)
  local P = self.P
  local vmin = 1.15 * P.VMIN_X
  local v_t = math.max(P.EXIT_V * P.VC, vmin)
  -- fast enough to get out against the wind, or it hangs behind the crest and sinks into the lee. Fades out over 30 m
  -- upwind of the crest, but never slower than the wind: that blows it back over
  local behind = s_r > 0
  v_t = math.max(v_t, self.head + PENETRATE * g3.clamp(1 + s_r / 30, 0.25, 1))
  -- below EXIT_H height comes first: climb on down to vmin, or over the lee to what still gets it out. Above it, dive a
  -- little if too slow.
  -- Height to give away in a dive: over the lee the ground is far down, and the calm air there costs no headwind.
  local room = behind and clr - 2.5 * P.HMARG or h_r - P.EXIT_H
  local v_low = behind and (h_r > 0 or room > 0) and math.max(vmin, self.head + PENETRATE - 3) or vmin
  local climb = 0.7 * (1 - ((h_r < P.EXIT_H and v_low or v_t) / math.max(s.tas, 1)) ^ 2)
  -- level off smoothly at hmax and, in the dive, when out of room
  local d = 1.5 * math.max(s.tas, 1)
  climb = g3.clamp(climb, -g3.clamp(room / d, 0, math.rad(behind and 20 or 10)),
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
  return a_des, math.min(P.NEXIT, 2 * (s.tas / P.VMIN_X) ^ 2), level, not behind and s.tas > vmin and s.tas < v_t + 2
end

-- Above the layer, pointing upwind and hardly getting anywhere: the loop is dying, leave while there is energy for it
function M:hanging(s, h_r)
  local va_hat = s.va_hat or g3.q_rotate(s.q, { x = 1, y = 0, z = 0 })
  return h_r > self.P.ZOFS and g3.dot(va_hat, self.site.lee) < -0.7 and s.tas < self.head + HANG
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

  -- latch: after a release, require the main switch to go LOW before taking control again
  if s.sw < (P.RIDGE > 0 and 1 or 2) then self.latched = false end
  if s.sw < 2 then self.ds_done, self.tries = false, 0 end
  if s.land and not self.land_was and not self.site.land then self.reason = "LAND ignored: no landing point" end
  self.land_was = s.land

  -- pilot override from any active state: immediate release, no manoeuvre
  if self.state ~= M.STANDBY and (s.sw == 0 or s.stick or not s.mode_ok or P.MODE == 0) then
    self:goto_state(M.STANDBY, s.stick and "stick" or (s.mode_ok and "switch" or "mode"))
    self.latched = true
  end

  local clr, s_r, h_r = self.site:clearance(s.p)
  local ppred = g3.axpy(s.p, P.TPRED, s.v)
  local clr_pred = self.site:clearance(ppred)
  log.clr, log.h = math.min(clr, clr_pred), h_r
  self:track_wind(s)

  -- --- STANDBY --------------------------------------------------------
  if self.state == M.STANDBY then
    local ready, why = self:ds_moment(s)
    local want = self:wanted(s)
    if want ~= self.refused then self.refused = nil end
    if want and not self.latched and not s.stick then -- a held stick would release it again at once
      if want == "DS" and ready and not (self.refused and P.RIDGE > 0) then -- else SEEK first, for more energy
        self:start_ds(s, h_r)
      else
        local soar, why_not = false, nil
        if want ~= "DS" or P.RIDGE > 0 then soar, why_not = self:ridge_readiness(s, want == "LAND") end
        -- a late takeover, not at the flick of the switch: not where the wind carries it over the crest
        if soar and self.refused and s_r > h_r - 10 then soar, why, why_not = false, "lee", "lee" end
        if soar then
          self:start_ridge(want == "LAND" and M.LAND or M.RIDGE, s, "engage")
        elseif not self.refused or s.t - self.t_refused > 10 then -- keeps trying, but not every flicker of the reason
          self.refused, self.t_refused = want, s.t
          self.reason = "not ready: " .. tostring(want == "DS" and why or why_not)
        end
      end
    end
    out.state, out.reason = self.state, self.reason
    if self.state == M.STANDBY then return out end
  end

  -- --- RIDGE, SEEK, LAND ------------------------------------------------------
  if SOARING[self.state] then
    local a_des, nlim = self:soar(s, log.clr, h_r)
    if a_des then return self:command(s, a_des, nlim, out) end
    if self.state == M.STANDBY then
      out.state, out.reason = self.state, self.reason
      return out
    end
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
    if s.tas < P.VMIN_X or self.state == M.LOOP and self:hanging(s, h_r) then why = "slow"
    elseif s.tas > P.VNE then why = "vne"
    elseif not s.ekf_ok then why = "ekf"
    elseif not s.gps_ok then why = "gps"
    elseif not s.rc_ok then why = "rc"
    elseif not s.fence_ok then why = "fence"
    elseif s.overrun then why = "overrun"
    elseif not wx_ok and (s.t - (self.last_wx_ok or s.t)) > P.WX_GRACE then why = wx_why
    elseif (s.tas * s.tas / (2 * G)) * 0.7 + h_r < P.EMARG then why = "energy reserve"
    elseif s.sw == 1 then why = "pilot"
    elseif self:wanted(s) == "LAND" then why = "land switch"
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
    -- pull up, but not into a stall, and once climbing also turn into the wind: downwind it carries deeper into the lee
    a_des, nlim = g3.scale(UP, 0.8 * P.NMAX * G), math.min(P.NMAX, 2 * (s.tas / P.VMIN_X) ^ 2)
    if s.v.z < 0 and g3.dot(s.v, self.site.lee) > 0 then a_des = g3.axpy(a_des, -0.5 * P.NMAX * G, self.site.lee) end
    if (s.t - self.t_state > P.ABORT_T) or (s.v.z < -3 and clr > P.HMARG and clr_pred > P.HMARG) then
      self:goto_state(M.EXIT, self.reason)
    end
  end

  if self.state == M.EXIT then
    -- not healthy: no time to slow down
    if not (s.ekf_ok and s.gps_ok and s.rc_ok and s.fence_ok) or s.overrun then self.quick = true end
    -- then only climb a little and level off
    local level, slow
    a_des, nlim, level, slow = self:slow_down(s, h_r, s_r, math.min(clr, clr_pred), self.quick and 2 * P.EXIT_H or P.EXIT_HMAX)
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
      local want, in_lee = self:wanted(s), false
      local land = want == "LAND"
      if not self.quick and (land or P.RIDGE > 0) then
        -- failed entry: no full loop yet (the first one counts from part-way round)
        local failed = self.loops < 2 and RETRY[self.reason]
        self.tries = failed and self.tries + 1 or 0
        self.ds_done = s.sw == 2 and (STOP[self.reason] or self.tries >= MAX_TRIES)
        if failed and self.ds_done then self.reason = self.reason .. ", " .. MAX_TRIES .. " tries" end
        local ok, why = self:ridge_readiness(s, land)
        in_lee = why == "lee"
        if ok then
          self:start_ridge(land and M.LAND or M.RIDGE, s, self.reason)
        elseif in_lee and want == "DS" and not self.ds_done and h_r > 30 and self:ds_moment(s) then
          self:start_ds(s, h_r) -- too deep in the lee to soar home, but the loop is right here
        end
        if self.state ~= M.EXIT then return self:command(s, a_des, nlim, out) end
      end
      self:goto_state(M.STANDBY, self.reason)
      self.latched = not in_lee or self.ds_done -- out of the lee it may take over again
      out.state, out.reason = self.state, self.reason
      return out
    end
  end

  if self.state == M.STANDBY then
    out.state, out.reason = self.state, self.reason
    return out
  end

  return self:command(s, a_des, nlim, out)
end

-- fill in the output for an active state
function M:command(s, a_des, nlim, out)
  local p, q, r, phi_e, along = self:fly_accel(s, a_des, nlim)
  local log = out.log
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
