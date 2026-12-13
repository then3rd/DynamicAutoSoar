-- ds/wxlink.lua: ground-station wind carried in COMMAND_LONG MAV_CMD_USER_1 (31010).
--   param1 W10   10 s mean speed at the mast, m/s
--   param2 DIR   10 s circular-mean direction the wind blows FROM, deg true
--   param3 GUST  max 3 s mean over the last 60 s, m/s
--   param4 W60   60 s mean speed, m/s
--   param5 SIGU  std dev of speed over 60 s, m/s
--   param6 SEQ   sequence number (wraps at 2^24)
--   param7 FLAGS bit0 station healthy, bit1 simulated source
-- Pure Lua: ds_soar.lua decodes the MAVLink message and passes the param table here.

local M = {}

M.CMD = 31010
M.FLAG_HEALTHY = 1
M.FLAG_SIM = 2

-- returns record or nil, reason
function M.parse(cmd, now_s)
  local W, dir = cmd.param1, cmd.param2
  local flags = math.floor(cmd.param7 or 0)
  if W == nil or dir == nil or W ~= W or dir ~= dir then return nil, "nan" end
  if W < 0 or W > 60 then return nil, "speed range" end
  if dir < 0 or dir >= 360.5 then return nil, "dir range" end
  if flags & M.FLAG_HEALTHY == 0 then return nil, "station unhealthy" end
  return {
    W = W, dir_from = dir % 360, gust = cmd.param3 or W, W60 = cmd.param4 or W, sigma = cmd.param5 or 0,
    seq = math.floor(cmd.param6 or 0), flags = flags, t_rx = now_s,
  }
end

-- snapshot for the state machine: {W, dir_from, age} or nil
function M.view(rec, now_s)
  if not rec then return nil end
  return { W = rec.W, dir_from = rec.dir_from, gust = rec.gust, age = now_s - rec.t_rx }
end

return M
