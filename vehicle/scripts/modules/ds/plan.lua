-- ds/plan.lua: place and size the loop from the airspeed, the site and (optionally) the ground-station wind.
-- New plans are rate-limited against the previous one so the loop never jumps under the aircraft.

local g3 = require("ds/geom")
local gd = require("ds/guidance")
local M = {}

local function ang_diff(a, b) return math.deg(g3.wrap_pi(math.rad(a - b))) end

-- wind direction-to azimuth, limited to within dir_max of the crest normal (lee_az)
function M.loop_azimuth(wind_from, lee_az, dir_max)
  local to = wind_from + 180.0
  local d = g3.clamp(ang_diff(to, lee_az), -dir_max, dir_max)
  return (lee_az + d) % 360, d
end

-- Rayleigh-cycle wind needed at mean airspeed V and period t (paper Eq. 4)
local function delta_v(V, t, vc, ld)
  local G = gd.G
  return G * t / (4 * ld) * ((V / vc) ^ 2 + (vc / V) ^ 2 + (2 * math.pi * vc / (G * t)) ^ 2)
end

-- Expected mean airspeed in wind W: largest V whose cheapest loop period (max of t_opt and the
-- load-limited period) needs no more than derate*W. Mirrors dsoar.planner.sizing.operating_point.
function M.v_expected(W, vc, ld, nplan, derate)
  local G = gd.G
  local function excess(V)
    local t_opt = (2 * math.pi * vc / G) / math.sqrt((V / vc) ^ 2 + (vc / V) ^ 2)
    local t_n = 2 * math.pi * V / (G * math.sqrt(nplan * nplan - 1))
    return delta_v(V, math.max(t_opt, t_n), vc, ld) - derate * W
  end
  local lo, hi = vc, 150.0
  if excess(lo) > 0 then return vc end
  if excess(hi) < 0 then return hi end
  for _ = 1, 40 do
    local mid = 0.5 * (lo + hi)
    if excess(mid) > 0 then hi = mid else lo = mid end
  end
  return 0.5 * (lo + hi)
end

-- P: parameter table, site: ds/site object, wind_from: deg or nil (crest normal), v_est: mean airspeed m/s,
-- prev: previous plan or nil, zadj: governor height adjustment m,
-- nplan: load factor to size for if not P.NPLAN, dirn: loop direction if not P.DIRN
function M.make(P, site, wind_from, v_est, prev, zadj, nplan, dirn)
  dirn = dirn or P.DIRN
  local az = wind_from and M.loop_azimuth(wind_from, site.lee_az, P.DIR_MAX) or site.lee_az
  local R = gd.plan_radius(v_est, P.VC, nplan or P.NPLAN, P.RMIN, P.RMAX)
  if prev then
    -- grow faster than shrink: a loop too small for the airspeed runs into the load limit. The top of the
    -- circle, where plans change, only moves up by dR*sin(tilt).
    R = g3.clamp(R, prev.R * (1 - P.RSTEP), prev.R * (1 + 3 * P.RSTEP))
    az = (prev.az + g3.clamp(ang_diff(az, prev.az), -P.AZSTEP, P.AZSTEP)) % 360
  end
  local tilt = math.rad(P.TILT)
  local s_c = P.XOFS > 0 and P.XOFS or (R * math.cos(tilt) + P.XMARG)
  local h_c = P.ZOFS + (zadj or 0)
  -- keep the whole circle clear of the surveyed terrain: raise the centre if needed
  local L = gd.loop(site:from_ridge(s_c, h_c), az, P.TILT, R, dirn)
  local worst = math.huge
  for i = 0, 23 do
    local c = site:clearance(gd.point(L, i * math.pi / 12))
    if c < worst then worst = c end
  end
  local raised = 0
  if worst < P.HMARG then
    raised = P.HMARG - worst
    L = gd.loop(site:from_ridge(s_c, h_c + raised), az, P.TILT, R, dirn)
  end
  L.s_c, L.h_c, L.raised, L.min_clear = s_c, h_c + raised, raised, worst + raised
  return L
end

return M
