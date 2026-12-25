-- EdgeTX function script for `dsoar-picasim --rc` with call-outs: sends CH1-8 over USB serial and plays the sound
-- files the PC names. Copy to /SCRIPTS/FUNCTIONS/ on the SD card; edgetx_USB_DS.yml runs it.
-- Needs SYS > Hardware > Serial ports > USB-VCP = LUA, and "USB Serial (VCP)" chosen when plugging in.

local buf = ""

local function run()
  local out = ""
  for i = 0, 7 do out = out .. getOutputValue(i) .. (i < 7 and "," or "\n") end
  serialWrite(out)

  local s = serialRead()
  while s ~= "" do -- up to a newline or the end of what has arrived
    buf = buf .. s
    if string.sub(buf, -1) == "\n" then
      playFile(string.sub(buf, 1, -2)) -- relative to /SOUNDS/<language>/
      buf = ""
    end
    s = serialRead()
  end
end

return { run = run }
