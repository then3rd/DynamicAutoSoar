--[[
 ds_soar.lua - autonomous leeside dynamic soaring for ArduPlane (4.7.x).

 Glue between ArduPilot bindings and the pure-Lua state machine in modules/ds/ (which the Python
 simulator also runs). Install:
   APM/scripts/ds_soar.lua
   APM/scripts/modules/ds/*.lua
   APM/scripts/modules/ds_site.lua            (generated: dsoar.tools.site)
   APM/scripts/modules/MAVLink/mavlink_msgs.lua, mavlink_msg_COMMAND_LONG.lua, mavlink_msg_COMMAND_ACK.lua
 Required firmware params: see vehicle/params/ds_common.parm.

 Fly FBWA/FBWB/CRUISE upwind of the crest, then use the main switch (RCx_OPTION = DS_SW_FN, default 300):
   HIGH dynamic soaring: ridge soars to seek an entry (SEEK), and tries again when the loop ends, up to 3 failures in a row
   MID  ridge soaring; from the loop it slows down and levels off first (DS_RIDGE 0: and then releases)
   LOW  released at once. So do any mode change and a stick deflection > DS_STICK, in any state.
 After a release, and after boot, the switch must go LOW before the script takes control again.
 LAND switch (RCx_OPTION = DS_LAND_FN, default 302): HIGH loses height by the landing point in the site file and
 holds there for the pilot to take over. It does not land. Off: back to what the main switch says.
 Loop direction: DS_DIRN, or a 3-position switch (RCx_OPTION = DS_DIR_FN, e.g. 301): HIGH clockwise,
 LOW counter-clockwise, MID automatic. Only read at engagement.
 DS_MODE: 0 off, 1 shadow (default: compute + log, never take control), 2 active.
--]]

local fsm_mod = require("ds/fsm")
local wxlink = require("ds/wxlink")
local Site = require("ds/site")
local mavlink_msgs = require("MAVLink/mavlink_msgs")

local MAV_SEVERITY = { EMERGENCY = 0, CRITICAL = 2, WARNING = 4, NOTICE = 5, INFO = 6 }
local MAV_RESULT_ACCEPTED, MAV_RESULT_DENIED = 0, 2
local PLANE_MODE = { FBWA = 5, FBWB = 6, CRUISE = 7 }

-- ---------------------------------------------------------------------------------------------
-- parameters: fixed order (indices are persistent, append only)
local PARAM_KEY, PREFIX = 88, "DS_"
local PARAM_ORDER = {
  "ENABLE", "MODE", "SW_FN", "GPS_MIN", "STICK", "WOVR_SPD", "WOVR_DIR", "RATE_HZ",
  "VC", "LDMAX", "NMAX", "NPLAN", "DERATE", "NEXIT", "RMIN", "RMAX", "RSTEP", "AZSTEP",
  "TILT", "ZOFS", "XOFS", "XMARG", "DIRN",
  "WMIN", "WMAX", "WK", "WX_TMO", "WX_GRACE", "DIR_MAX",
  "VMIN_X", "VNE", "VMAX", "HMARG", "TPRED", "EMARG", "EDROP", "NEGLOOPS",
  "APP", "CAPL", "TAU", "ROLL_TC", "KN", "LIFTMIN",
  "MAXLOOPS", "ECAP", "EPATH", "CAPT_TMO", "EXIT_H", "EXIT_T", "ABORT_T",
  "WX_USE", "UNL_T", "EXIT_V", "EXIT_HMAX", "EXIT_TMO", "DIR_FN",
  "RIDGE", "LAND_FN", "RDG_H", "RDG_S", "RDG_LEG", "LAND_H",
} -- 62 of the 63 that ArduPilot allows in a table
local GLUE_DEFAULTS = {
  ENABLE = 1, MODE = 1, SW_FN = 300, GPS_MIN = 6, STICK = 0.5, WOVR_SPD = 0, WOVR_DIR = 0, RATE_HZ = 50, DIR_FN = 0,
  LAND_FN = 302,
}

local function bind_param(name)
  local p = Parameter()
  assert(p:init(name), "DS: could not find param " .. name)
  return p
end

assert(param:add_table(PARAM_KEY, PREFIX, #PARAM_ORDER), "DS: could not add param table")
local params = {}
for i, name in ipairs(PARAM_ORDER) do
  local default = GLUE_DEFAULTS[name]
  if default == nil then default = fsm_mod.DEFAULTS[name] end
  assert(default ~= nil, "DS: no default for " .. name)
  assert(param:add_param(PARAM_KEY, i, name, default), "DS: could not add param " .. name)
  params[name] = bind_param(PREFIX .. name)
end

local function read_params()
  local t = {}
  for name, p in pairs(params) do t[name] = p:get() end
  return t
end

local RCMAP_ROLL = bind_param("RCMAP_ROLL")
local RCMAP_PITCH = bind_param("RCMAP_PITCH")

-- ---------------------------------------------------------------------------------------------
-- site
local site_ok, site_t = pcall(require, "ds_site")
if not site_ok then
  gcs:send_text(MAV_SEVERITY.CRITICAL, "DS: no ds_site.lua - DS disabled")
  site_t = nil
end
local site, fsm = nil, nil

local function crest_ned()
  local origin = ahrs:get_origin()
  if not origin then return nil end
  local crest = Location()
  crest:lat(math.floor(site_t.crest_lat * 1e7 + 0.5))
  crest:lng(math.floor(site_t.crest_lon * 1e7 + 0.5))
  crest:alt(math.floor(site_t.crest_alt * 100 + 0.5)) -- cm AMSL (absolute frame)
  local d = origin:get_distance_NED(crest)
  return { x = d:x(), y = d:y(), z = d:z() }
end

-- ---------------------------------------------------------------------------------------------
-- MAVLink wind uplink
local COMMAND_LONG_ID = mavlink_msgs.get_msgid("COMMAND_LONG")
local msg_map = { [COMMAND_LONG_ID] = "COMMAND_LONG" }
mavlink:init(4, 1)
mavlink:register_rx_msgid(COMMAND_LONG_ID)
mavlink:block_command(wxlink.CMD)
local wx_rec = nil

local function now_s() return millis():tofloat() * 0.001 end

local function poll_mavlink()
  for _ = 1, 4 do
    local msg, chan = mavlink:receive_chan()
    if not msg then return end
    local m = mavlink_msgs.decode(msg, msg_map)
    if m and m.msgid == COMMAND_LONG_ID and m.command == wxlink.CMD then
      local rec, why = wxlink.parse(m, now_s())
      if rec then wx_rec = rec end
      logger:write("DSWX", "W,Dir,Gst,W60,Sig,Seq,Fl,Ok", "fffffffB",
        m.param1, m.param2, m.param3, m.param4, m.param5, m.param6, m.param7, rec and 1 or 0)
      local ack = {
        command = m.command, result = rec and MAV_RESULT_ACCEPTED or MAV_RESULT_DENIED, progress = 0,
        result_param2 = math.floor(m.param6 or 0), target_system = m.sysid, target_component = m.compid,
      }
      mavlink:send_chan(chan, mavlink_msgs.encode("COMMAND_ACK", ack))
      if not rec then gcs:send_text(MAV_SEVERITY.WARNING, "DS: wind msg rejected: " .. why) end
    end
  end
end

-- ---------------------------------------------------------------------------------------------
-- sensor snapshot
local function v3(v) return { x = v:x(), y = v:y(), z = v:z() } end

local function snapshot(P, t, dt)
  local pos = ahrs:get_relative_position_NED_origin()
  local vel = ahrs:get_velocity_NED()
  local quat = ahrs:get_quaternion()
  local acc = ahrs:get_accel()
  if not (pos and vel and quat and acc) then return nil end
  local eas = ahrs.airspeed_EAS and ahrs:airspeed_EAS() or ahrs:airspeed_estimate()
  local tas = (eas or 0) * ahrs:get_EAS2TAS()

  local sw = 0
  local sw_pos = rc:get_aux_cached(math.floor(P.SW_FN))
  if sw_pos then sw = sw_pos end
  local dir_pos = P.DIR_FN > 0 and rc:get_aux_cached(math.floor(P.DIR_FN))

  local land = P.LAND_FN > 0 and rc:get_aux_cached(math.floor(P.LAND_FN)) == 2

  local stick = false
  local rch = rc:get_channel(RCMAP_ROLL:get())
  local pch = rc:get_channel(RCMAP_PITCH:get())
  if rch and pch then
    stick = math.abs(rch:norm_input_dz()) > P.STICK or math.abs(pch:norm_input_dz()) > P.STICK
  end

  local wx = wxlink.view(wx_rec, t)
  if P.WOVR_SPD > 0 then wx = { W = P.WOVR_SPD, dir_from = P.WOVR_DIR, gust = P.WOVR_SPD, age = 0 } end

  local mode = vehicle:get_mode()
  local gps_status = gps:status(gps:primary_sensor())
  return {
    t = t, p = v3(pos), v = v3(vel), q = { w = quat:q1(), x = quat:q2(), y = quat:q3(), z = quat:q4() },
    f_body = v3(acc), tas = tas,
    ekf_ok = ahrs:healthy(), gps_ok = gps_status >= P.GPS_MIN, rc_ok = rc:has_valid_input(),
    mode = mode, fence_ok = fence:get_breaches() == 0, overrun = dt > 3.0 / P.RATE_HZ,
    sw = sw, land = land, stick = stick, wx = wx, dirn = dir_pos and dir_pos - 1 or nil,
  }
end

-- ---------------------------------------------------------------------------------------------
local engaged, base_mode, dsa_tick = false, nil, false
local last_t, last_state, last_reason, last_loop_n, last_param_t, last_status_t = nil, -1, nil, 0, -10, -10
local aux_id = arming:get_aux_auth_id()

local function release(why)
  if engaged then
    vehicle:nav_scripting_enable(255)
    engaged = false
    gcs:send_text(MAV_SEVERITY.NOTICE, "DS: released (" .. tostring(why) .. ")")
  end
end

local function update()
  local t = now_s()
  local dt = last_t and (t - last_t) or 0
  last_t = t
  poll_mavlink()

  if t - last_param_t > 1.0 then
    last_param_t = t
    local P = read_params()
    if fsm then fsm:set_params(P) end
    if aux_id then
      if P.ENABLE > 0 and not site_t then
        arming:set_aux_auth_failed(aux_id, "DS: no site file")
      else
        arming:set_aux_auth_passed(aux_id)
      end
    end
  end
  local P = fsm and fsm.P or read_params()
  local period = 1000.0 / math.max(P.RATE_HZ, 10)

  if P.ENABLE <= 0 or not site_t then
    release("disabled")
    return update, 200
  end
  if not fsm then
    local c = crest_ned()
    if not c then return update, 500 end -- wait for EKF origin
    site = Site.new(site_t, c)
    fsm = fsm_mod.new(read_params(), site)
    fsm.latched = true -- a switch left on at boot must be cycled first
    gcs:send_text(MAV_SEVERITY.INFO, string.format("DS: site %s, crest NED %.0f %.0f %.0f", site.name, c.x, c.y, c.z))
  end

  local s = snapshot(P, t, dt)
  if not s then
    release("no nav")
    return update, period
  end
  -- base-mode check: allowed modes before engaging, unchanged mode while engaged
  if fsm.state == fsm_mod.STANDBY then
    s.mode_ok = s.mode == PLANE_MODE.FBWA or s.mode == PLANE_MODE.FBWB or s.mode == PLANE_MODE.CRUISE
  else
    s.mode_ok = (s.mode == base_mode)
  end

  local out = fsm:update(s)

  if out.engage and P.MODE >= 2 then
    if not engaged then
      base_mode = s.mode
      engaged = vehicle:nav_scripting_enable(s.mode)
      if not engaged then gcs:send_text(MAV_SEVERITY.WARNING, "DS: nav_scripting_enable refused") end
    end
    if engaged then
      vehicle:set_target_throttle_rate_rpy(0, out.p, out.q, out.r)
      vehicle:set_rudder_offset(0, true)
    end
  else
    if fsm.state == fsm_mod.STANDBY then base_mode = s.mode end
    release(out.reason)
  end

  if out.state ~= last_state or out.reason ~= last_reason then
    gcs:send_text(MAV_SEVERITY.NOTICE, string.format("DS: %s (%s)", fsm_mod.NAMES[out.state], tostring(out.reason)))
    if out.state == fsm_mod.ENTRY then
      gcs:send_text(MAV_SEVERITY.NOTICE, "DS: turning " .. (fsm.L.dirn >= 0 and "clockwise" or "counter-clockwise"))
    end
    last_state, last_reason = out.state, out.reason
  end
  -- air data at half rate in every state (incl. pilot-flown DS) for off-board shear-layer reconstruction
  dsa_tick = not dsa_tick
  if dsa_tick then
    local clr, sr, hr = site:clearance(s.p)
    logger:write("DSA", "S,H,Clr,Tas,VN,VE,VD,Q1,Q2,Q3,Q4,Nz", "ffffffffffff",
      sr, hr, clr, s.tas, s.v.x, s.v.y, s.v.z, s.q.w, s.q.x, s.q.y, s.q.z, -s.f_body.z / 9.80665)
  end
  local lg = out.log
  if out.state ~= fsm_mod.STANDBY then
    logger:write("DSG", "St,Th,R,Er,En,Nc,Nm,Pc,Qc,Rc,Tas,H,Clr,Dt", "Bfffffffffffff",
      out.state, lg.th or 0, lg.R or 0, lg.er or 0, lg.en or 0, lg.ncmd or 0, lg.nmeas or 0,
      out.p, out.q, out.r, s.tas, lg.h or 0, lg.clr or 0, dt)
  end
  local ll = fsm.last_loop
  if ll and ll.n ~= last_loop_n then
    last_loop_n = ll.n
    logger:write("DSL", "N,V,E,Npk,R", "Iffff", ll.n, ll.v, ll.e, ll.npk, ll.R)
  end
  if t - last_status_t > 0.5 then
    last_status_t = t
    gcs:send_named_float("DS_ST", out.state)
    gcs:send_named_float("DS_RDY", fsm.ready and 1 or 0)
    if s.wx then gcs:send_named_float("DS_WAGE", s.wx.age) end
  end
  return update, period
end

local function protected()
  local ok, ret, delay = pcall(update)
  if not ok then
    gcs:send_text(MAV_SEVERITY.CRITICAL, "DS: error " .. tostring(ret))
    pcall(release, "error")
    return protected, 1000
  end
  return protected, delay
end

gcs:send_text(MAV_SEVERITY.INFO, "DS: ds_soar loaded")
return protected, 1000
