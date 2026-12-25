-- ds/guidance.lua: track a tilted circle in a ground-fixed frame by pointing the lift vector.
--
-- Loop geometry (NED): xw = horizontal unit along the wind (direction-to), up = (0,0,-1),
--   e1 = dirn * (crosswind unit), e2 = -cos(tilt)*xw + sin(tilt)*up, C(th) = c + R(cos th e1 + sin th e2)
-- th increases along the flight: th=0 climbing upwind across the layer (at centre height),
-- th=90 top (upwind, high, in the wind), th=180 descending downwind across the layer,
-- th=270 bottom (downwind, low, in the calm lee).
-- Seen from above, dirn 1 turns clockwise and -1 counter-clockwise, for any wind direction.
--
-- Control: a vector field gives a desired ground-velocity direction that converges on the circle;
-- the desired acceleration (curvature feed-forward + velocity-direction error) is turned into the
-- aerodynamic lift vector that produces it, then into body roll/pitch/yaw rate commands for
-- vehicle:set_target_throttle_rate_rpy(). Airspeed is not controlled: it comes from the wind.

local g3 = require("ds/geom")
local M = {}

local G = 9.80665
local UP = { x = 0, y = 0, z = -1 }
local GVEC = { x = 0, y = 0, z = G }

-- build loop frame
function M.loop(center, wind_to_az, tilt_deg, radius, dirn)
  local xw = g3.az_unit(wind_to_az)
  local cw = { x = -xw.y, y = xw.x, z = 0 } -- 90 deg right of the wind direction
  local e1 = g3.scale(cw, dirn >= 0 and 1 or -1)
  local t = math.rad(tilt_deg)
  local e2 = g3.add(g3.scale(xw, -math.cos(t)), g3.scale(UP, math.sin(t)))
  return { c = center, e1 = e1, e2 = e2, n = g3.cross(e1, e2), R = radius, xw = xw, tilt = t,
           az = wind_to_az, dirn = dirn }
end

function M.point(L, th)
  return g3.add(L.c, g3.add(g3.scale(L.e1, L.R * math.cos(th)), g3.scale(L.e2, L.R * math.sin(th))))
end

-- project position/velocity onto loop: returns th, e_r, e_n, rhat, that, v_t, edot_r, edot_n
function M.project(L, p, v)
  local d = g3.sub(p, L.c)
  local a1, a2, an = g3.dot(d, L.e1), g3.dot(d, L.e2), g3.dot(d, L.n)
  local th = g3.wrap_2pi(math.atan(a2, a1))
  local c, s = math.cos(th), math.sin(th)
  local rhat = g3.add(g3.scale(L.e1, c), g3.scale(L.e2, s))
  local that = g3.add(g3.scale(L.e1, -s), g3.scale(L.e2, c))
  return {
    th = th, e_r = math.sqrt(a1 * a1 + a2 * a2) - L.R, e_n = an, rhat = rhat, that = that,
    v_t = g3.dot(v, that), edot_r = g3.dot(v, rhat), edot_n = g3.dot(v, L.n),
  }
end

-- Desired inertial acceleration to converge on and follow the loop.
-- k.app: max approach slope (tan), k.L: capture length m, k.tau: velocity-direction time constant s
function M.path_accel(L, pr, v, k)
  local vg = g3.norm(v)
  local cr = -k.app * g3.clamp(pr.e_r / k.L, -1, 1)
  local cn = -k.app * g3.clamp(pr.e_n / k.L, -1, 1)
  local dir = g3.unit(g3.add(pr.that, g3.add(g3.scale(pr.rhat, cr), g3.scale(L.n, cn))))
  local vdes = g3.scale(dir, vg)
  local a = g3.scale(g3.sub(vdes, v), 1.0 / k.tau)
  -- curvature feed-forward, faded out far from the path
  local e = math.sqrt(pr.e_r * pr.e_r + pr.e_n * pr.e_n) / k.L
  local ff = math.max(pr.v_t, 0) ^ 2 / L.R * math.exp(-e * e)
  return g3.axpy(a, -ff, pr.rhat)
end

-- Fly a fixed direction (unit) with the same velocity-direction law (used for exit / abort).
function M.dir_accel(dir, v, tau)
  local vdes = g3.scale(dir, g3.norm(v))
  return g3.scale(g3.sub(vdes, v), 1.0 / tau)
end

-- Specific lift vector (perpendicular to air velocity) that gives the desired acceleration's
-- components perpendicular to the air velocity. Drag (along air velocity) is not controllable.
function M.lift_for_accel(a_des, va_hat)
  return g3.perp(g3.sub(a_des, GVEC), va_hat)
end

-- Rate commands (rad/s) from a desired specific lift vector.
-- s: {q (body->NED), tas, f_body (measured specific force, body), va_hat}
-- k: {roll_tc, kn, nmax, lift_min}
function M.rates_for_lift(fl, s, k)
  local fmag
  fl, fmag = g3.unit(fl)
  local lim = k.nmax * G
  if fmag > lim then fmag = lim end
  local fb = g3.q_rotate_inv(s.q, fl) -- desired lift direction in body
  local tas = math.max(s.tas, 3.0)
  local p_cmd = 0
  local phi_e = 0
  if fmag > k.lift_min * G then
    phi_e = math.atan(fb.y, -fb.z)
    -- the direction of a small lift vector is mostly noise: fade roll in between 1 and 3 x lift_min
    p_cmd = phi_e / k.roll_tc * math.min((fmag / G - k.lift_min) / (2 * k.lift_min), 1)
  end
  -- lift to generate along body -z, only as much as the lift vector is aligned
  local along = fmag * math.max(math.cos(phi_e), 0)
  local zb = g3.q_rotate(s.q, { x = 0, y = 0, z = 1 })
  local yb = g3.q_rotate(s.q, { x = 0, y = 1, z = 0 })
  local g_up = -g3.dot(GVEC, zb) -- gravity along body -z
  local meas = -s.f_body.z -- measured normal specific force (accelerometer)
  local q_cmd = (along + g_up) / tas + k.kn * (along - meas) / (tas * tas)
  local r_cmd = g3.dot(GVEC, yb) / tas
  return p_cmd, q_cmd, r_cmd, phi_e, along
end

-- radius plan: bounded by Vc^2/g (optimum diameter) and the load-factor limit at airspeed v
function M.plan_radius(v, vc, nmax, rmin, rmax)
  local r = math.max(vc * vc / G, v * v / (G * math.sqrt(nmax * nmax - 1)), rmin)
  return math.min(r, rmax)
end

M.G = G
return M
