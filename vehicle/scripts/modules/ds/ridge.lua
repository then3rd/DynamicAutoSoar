-- ds/ridge.lua: slope soaring and height loss, both back and forth along the crest on its windward side.
-- Gives a desired acceleration and load limit; ds/fsm.lua turns them into rate commands.
--
-- Guidance is on the air velocity: a heading that makes good the track (crabbing into the wind), and a flight path
-- angle that holds the airspeed. Height is not controlled below the target height: it comes from the lift.

local g3 = require("ds/geom")
local gd = require("ds/guidance")
local M = {}
M.__index = M

local V, V_DS, V_FAST = 1.1, 1.6, 1.8 -- airspeed, x VC: soaring, diving into DS, too high
local BANK, BANK_LAND = 50, 60 -- deg, in turns: soaring, losing height
local TAU = 0.8 -- s, velocity-direction time constant
local TAU_W = 3 -- s, wind estimate filter
local LAND_OUT, LAND_LEG = 20, 50 -- losing height: this much further upwind, m, and leg length, m
local LAND_SINK, LAND_FAR = 0.8, 80 -- losing height: sinks slower than this, m/s: move out, by up to this much more, m
local LAND_V = 0.8 -- losing height: this much faster while well above the target, x VC (drag grows with V^2)

function M.new(site)
  return setmetatable({ site = site, side = nil, w = nil, t = nil }, M)
end

-- height above the crest at which LAND holds
function M.land_height(P, site) return site.land.h + P.LAND_H end

-- mode: "ridge", "ds" (soar, and once there is height for it gain speed for DS on a leg in direction dirn, see
-- M:ds_moment in ds/fsm.lua), "land" or "leave" (turn into the wind, level off).
-- Returns the desired acceleration, the load limit, and whether the aircraft is level and heading upwind.
-- self.holding tells whether LAND is down at its height.
function M:guide(P, s, mode, dirn)
  local site = self.site
  local xb = g3.q_rotate(s.q, { x = 1, y = 0, z = 0 })
  local va = g3.scale(xb, s.tas)
  local lee, along = site.lee, site.along
  local s_r, h, c = site:to_ridge(s.p)
  if not self.side then self.side = g3.dot(s.v, along) >= 0 and 1 or -1 end

  -- wind, from ground velocity minus air velocity
  local w = g3.sub(s.v, va)
  local dt = self.t and math.max(s.t - self.t, 0) or 0
  self.t = s.t
  self.w = self.w and g3.axpy(self.w, math.min(dt / TAU_W, 1), g3.sub(w, self.w)) or w
  local wind = math.sqrt(self.w.x ^ 2 + self.w.y ^ 2)

  local h_max, leg, c0, v_ref, bank, out = P.RDG_H, P.RDG_LEG, 0, V, BANK, 0
  self.holding = false
  if mode == "land" then
    h_max, c0 = M.land_height(P, site), site.land.c
    -- start back in time: the way in costs about 1 m of height per 8 m
    self.down = h < h_max + (self.down and 12 or 6) + math.max(-P.RDG_S - s_r - 30, 0) / 8
    self.holding = self.down and math.abs(c - c0) < leg / 2 + 40
    if self.down then
      self.far = 0
    else
      self.far = g3.clamp((self.far or 0) + 2 * (LAND_SINK - s.v.z) * dt, 0, LAND_FAR)
      local high = g3.clamp((h - h_max - 6) / 15, 0, 1) -- the speed turns back into height on the way out of this
      leg, bank, out, v_ref = LAND_LEG, BANK_LAND, LAND_OUT + self.far, V + high * LAND_V
    end
  else
    self.down, self.far = false, 0
    if mode == "ds" and dirn * self.side <= 0 and c * self.side > -50 and c * self.side < 25
      and h + (s.tas ^ 2 - (1.42 * P.VC) ^ 2) / (2 * gd.G) > 3.5 then
      v_ref = V_DS
    end
  end
  -- too high: first faster, then further out of the lift
  local over = math.max(h - h_max, 0)
  v_ref = v_ref + math.min(over / 10, 1) * math.max(V_FAST - v_ref, 0) * (out > 0 and 0 or 1)
  out = out + g3.clamp(2 * (over - 10), 0, 40)
  v_ref = math.max(v_ref * P.VC, 1.3 * wind) -- fast enough not to be blown over the back

  -- track line: clear of the slope at the present height
  local s_t, clr = -P.RDG_S, 2 * P.HMARG + 3
  while h - site:terrain_h(s_t) < clr and s_t > site.profile[1][1] do s_t = s_t - 3 end
  s_t = s_t - out

  if (c - c0) * self.side > leg / 2 then self.side = -self.side end

  local gamma = g3.clamp(0.04 * (s.tas - v_ref), -0.5, 0.35)
  local hdg = g3.unit({ x = xb.x, y = xb.y, z = 0 })
  local upwind = g3.scale(lee, -1)
  local to = upwind
  if mode ~= "leave" then
    -- airspeed across the crest that closes on the track line, against the wind; the rest goes along it
    local cross = g3.clamp((s_t - s_r) / 4, -8, 16) - g3.dot(self.w, lee)
    cross = g3.clamp(cross / math.max(s.tas, 1), -0.95, 0.8)
    to = g3.axpy(g3.scale(lee, cross), self.side * math.sqrt(1 - cross * cross), along)
    -- turn away from the hill, unless so far out that a half turn downwind has room, wind drift included
    local r = s.tas ^ 2 / (gd.G * math.tan(math.rad(bank)))
    local room = s_t - s_r > 2 * r + wind * math.pi * r / math.max(s.tas, 1)
    if g3.dot(hdg, to) < -0.2 and not room then
      to = g3.dot(hdg, upwind) > 0.6 and g3.scale(along, self.side) or upwind -- once upwind, carry on round
    end
  end
  local dir = g3.add(g3.scale(to, math.cos(gamma)), { x = 0, y = 0, z = -math.sin(gamma) })
  local a = gd.dir_accel(dir, va, TAU)
  -- limit the bank, not the lift: height first
  local lat, lim = math.sqrt(a.x * a.x + a.y * a.y), gd.G * math.tan(math.rad(bank))
  if lat > lim then a.x, a.y = a.x * lim / lat, a.y * lim / lat end
  a.z = g3.clamp(a.z, -gd.G, 0.7 * gd.G)

  local wing = g3.q_rotate(s.q, { x = 0, y = 1, z = 0 })
  local level = math.abs(wing.z) < 0.17 and g3.dot(hdg, upwind) > 0.8
  return a, math.min(P.NEXIT, 1.6 * (s.tas / P.VMIN_X) ^ 2), level
end

return M
