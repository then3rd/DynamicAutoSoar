-- ds/geom.lua: small 3-vector and quaternion helpers on plain tables (no ArduPilot bindings), so the
-- guidance code runs identically on the vehicle (Lua 5.3) and under lupa in the Python simulator.
-- Vectors are {x=,y=,z=} in NED. Quaternions are {w=,x=,y=,z=} rotating body -> NED.

local M = {}

local sqrt, atan, abs = math.sqrt, math.atan, math.abs

function M.v(x, y, z) return { x = x, y = y, z = z } end
function M.add(a, b) return { x = a.x + b.x, y = a.y + b.y, z = a.z + b.z } end
function M.sub(a, b) return { x = a.x - b.x, y = a.y - b.y, z = a.z - b.z } end
function M.scale(a, s) return { x = a.x * s, y = a.y * s, z = a.z * s } end
function M.dot(a, b) return a.x * b.x + a.y * b.y + a.z * b.z end
function M.cross(a, b)
  return { x = a.y * b.z - a.z * b.y, y = a.z * b.x - a.x * b.z, z = a.x * b.y - a.y * b.x }
end
function M.norm(a) return sqrt(a.x * a.x + a.y * a.y + a.z * a.z) end
function M.unit(a)
  local n = M.norm(a)
  if n < 1e-9 then return { x = 0, y = 0, z = 0 }, 0 end
  return { x = a.x / n, y = a.y / n, z = a.z / n }, n
end
-- a + s*b
function M.axpy(a, s, b) return { x = a.x + s * b.x, y = a.y + s * b.y, z = a.z + s * b.z } end
-- component of a perpendicular to unit u
function M.perp(a, u) return M.axpy(a, -M.dot(a, u), u) end

function M.clamp(x, lo, hi)
  if x < lo then return lo elseif x > hi then return hi end
  return x
end

-- wrap angle to [-pi, pi)
function M.wrap_pi(a)
  local two = 2 * math.pi
  a = (a + math.pi) % two
  return a - math.pi
end
function M.wrap_2pi(a) return a % (2 * math.pi) end
function M.atan2(y, x) return atan(y, x) end -- Lua 5.3 two-argument atan

-- horizontal unit vector for an azimuth (deg true, 0 = north)
function M.az_unit(az_deg)
  local a = math.rad(az_deg)
  return { x = math.cos(a), y = math.sin(a), z = 0 }
end

-- quaternion rotation body -> NED: q * v * q^-1
function M.q_rotate(q, v)
  local w, x, y, z = q.w, q.x, q.y, q.z
  -- t = 2 * cross(q.xyz, v)
  local tx = 2 * (y * v.z - z * v.y)
  local ty = 2 * (z * v.x - x * v.z)
  local tz = 2 * (x * v.y - y * v.x)
  return {
    x = v.x + w * tx + (y * tz - z * ty),
    y = v.y + w * ty + (z * tx - x * tz),
    z = v.z + w * tz + (x * ty - y * tx),
  }
end
-- NED -> body
function M.q_rotate_inv(q, v)
  return M.q_rotate({ w = q.w, x = -q.x, y = -q.y, z = -q.z }, v)
end

-- body axes expressed in NED
function M.body_axes(q)
  return M.q_rotate(q, { x = 1, y = 0, z = 0 }), M.q_rotate(q, { x = 0, y = 1, z = 0 }),
      M.q_rotate(q, { x = 0, y = 0, z = 1 })
end

function M.q_from_euler(roll, pitch, yaw)
  local cr, sr = math.cos(roll / 2), math.sin(roll / 2)
  local cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
  local cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
  return {
    w = cr * cp * cy + sr * sp * sy,
    x = sr * cp * cy - cr * sp * sy,
    y = cr * sp * cy + sr * cp * sy,
    z = cr * cp * sy - sr * sp * cy,
  }
end

M.abs = abs
return M
