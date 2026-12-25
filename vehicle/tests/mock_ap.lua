-- mock_ap.lua: minimal stand-ins for the ArduPilot scripting bindings used by ds_soar.lua, so the
-- real script can run under lupa (Lua 5.3) against the Python glider simulator.
-- State is shared through the global SIM table, which the test harness writes and reads.

SIM = {
  t_ms = 0, mode = 5, sw = 0, roll_in = 0, pitch_in = 0, rc_ok = true, gps_status = 6, healthy = true,
  breaches = 0, pos = { 0, 0, 0 }, vel = { 0, 0, 0 }, quat = { 1, 0, 0, 0 }, accel = { 0, 0, -9.8 },
  eas = 20, eas2tas = 1, origin = { lat = 35.0, lon = -118.0, alt = 1000.0 },
  rx = {}, tx = {}, texts = {}, logs = {}, named = {}, params = {},
  scripting_mode = nil, cmd = nil, enable_calls = {}, aux_auth = nil,
}

local function V3(x, y, z)
  return { x = function() return x end, y = function() return y end, z = function() return z end }
end

function millis()
  local v = SIM.t_ms
  return { tofloat = function() return v end }
end

-- Location (flat earth about the origin is plenty for a site a few hundred metres across)
local function mkloc(lat, lon, alt)
  local L = { _lat = lat or 0, _lng = lon or 0, _alt = alt or 0 }
  function L:lat(v) if v then self._lat = v else return self._lat end end
  function L:lng(v) if v then self._lng = v else return self._lng end end
  function L:alt(v) if v then self._alt = v else return self._alt end end
  function L:get_distance_NED(o)
    local R = 6378137.0
    local dn = (o._lat - self._lat) * 1e-7 * math.pi / 180 * R
    local de = (o._lng - self._lng) * 1e-7 * math.pi / 180 * R * math.cos(self._lat * 1e-7 * math.pi / 180)
    local dd = (self._alt - o._alt) * 0.01
    return V3(dn, de, dd)
  end
  return L
end
function Location() return mkloc() end

ahrs = {}
function ahrs:get_origin()
  local o = SIM.origin
  return mkloc(math.floor(o.lat * 1e7 + 0.5), math.floor(o.lon * 1e7 + 0.5), math.floor(o.alt * 100 + 0.5))
end
function ahrs:get_relative_position_NED_origin() return V3(SIM.pos[1], SIM.pos[2], SIM.pos[3]) end
function ahrs:get_velocity_NED() return V3(SIM.vel[1], SIM.vel[2], SIM.vel[3]) end
function ahrs:get_quaternion()
  local q = SIM.quat
  return { q1 = function() return q[1] end, q2 = function() return q[2] end,
           q3 = function() return q[3] end, q4 = function() return q[4] end }
end
function ahrs:get_accel() return V3(SIM.accel[1], SIM.accel[2], SIM.accel[3]) end
function ahrs:airspeed_EAS() return SIM.eas end
function ahrs:get_EAS2TAS() return SIM.eas2tas end
function ahrs:healthy() return SIM.healthy end

gps = {}
function gps:status(_) return SIM.gps_status end
function gps:primary_sensor() return 0 end

rc = {}
function rc:has_valid_input() return SIM.rc_ok end
-- the DS switch is SIM.sw, any other aux function SIM.aux<number> (nil: no reading)
function rc:get_aux_cached(fn)
  if fn == SIM.params.DS_SW_FN then return SIM.sw end
  return SIM["aux" .. fn]
end
function rc:get_channel(n)
  return { norm_input_dz = function() if n == 1 then return SIM.roll_in else return SIM.pitch_in end end }
end

fence = {}
function fence:get_breaches() return SIM.breaches end

vehicle = {}
function vehicle:get_mode() return SIM.mode end
function vehicle:nav_scripting_enable(m)
  table.insert(SIM.enable_calls, m)
  if m == 255 then SIM.scripting_mode = nil else SIM.scripting_mode = m end
  return true
end
function vehicle:set_target_throttle_rate_rpy(thr, p, q, r)
  assert(SIM.scripting_mode, "rate target sent while scripting not enabled")
  SIM.cmd = { thr, p, q, r }
end
function vehicle:set_rudder_offset(_, _) end

arming = {}
function arming:get_aux_auth_id() return 1 end
function arming:set_aux_auth_passed(_) SIM.aux_auth = "passed" end
function arming:set_aux_auth_failed(_, msg) SIM.aux_auth = msg end

local param_store = { RCMAP_ROLL = 1, RCMAP_PITCH = 2 }
SIM.params = param_store
local tables = {}
param = {}
function param:add_table(key, prefix, n) tables[key] = prefix; return true end
function param:add_param(key, idx, name, default)
  local full = tables[key] .. name
  if param_store[full] == nil then param_store[full] = default end
  return true
end
function Parameter()
  local P = { name = nil }
  function P:init(name) if param_store[name] == nil then return false end self.name = name return true end
  function P:get() return param_store[self.name] end
  return P
end

mavlink = {}
function mavlink:init(_, _) end
function mavlink:register_rx_msgid(_) end
function mavlink:block_command(_) end
function mavlink:receive_chan()
  local m = table.remove(SIM.rx, 1)
  if m then return m, 0 end
  return nil
end
function mavlink:send_chan(chan, id, payload) table.insert(SIM.tx, { chan = chan, id = id, payload = payload }) end

gcs = {}
function gcs:send_text(sev, txt) table.insert(SIM.texts, txt) end
function gcs:send_named_float(name, v) SIM.named[name] = v end

logger = {}
function logger:write(name, labels, fmt, ...)
  SIM.logs[name] = (SIM.logs[name] or 0) + 1
end

-- build a mavlink_message_t (as the ArduPilot binding hands it to Lua) for a COMMAND_LONG
function SIM.make_command_long(fields, sysid, compid)
  local mm = require("MAVLink/mavlink_msgs")
  local id, payload = mm.encode("COMMAND_LONG", fields)
  local map = require("MAVLink/mavlink_msg_COMMAND_LONG")
  local hdr_rest = string.pack("<BBBBBBI3", #payload, 0, 0, 0, sysid or 250, compid or 191, id)
  local crc = mm.generateCRC(hdr_rest .. payload .. string.char(map.crc_extra))
  return string.pack("<HB", crc, 0xFD) .. hdr_rest .. payload
end
-- decode sent COMMAND_ACK payloads -> list of {command, result, result_param2}
function SIM.ack_results()
  local out = {}
  for _, m in ipairs(SIM.tx) do
    local cmd, res, _, p2 = string.unpack("<I2BBi4", m.payload)
    table.insert(out, { command = cmd, result = res, seq = p2 })
  end
  return out
end
function SIM.queue_command_long(fields, sysid, compid)
  table.insert(SIM.rx, SIM.make_command_long(fields, sysid, compid))
end

return SIM
