--[[
  Hobbywing Platinum HV 260A Dual-ESC Driver (Burst-Safe Atomic MAVLink TUNNEL + DataFlash HW26)
--]]

---@diagnostic disable: param-type-mismatch

local KEY, PFX = 44, "ESC_HW_"
local floor, fmt, pack, rep = math.floor, string.format, string.pack, string.rep
local upd_rpm, upd_telem = esc_telem.update_rpm, esc_telem.update_telem_data

local function add_p(name, idx, def)
  assert(param:add_param(KEY, idx, name, def))
  local p = Parameter()
  assert(p:init(PFX .. name))
  return p
end

assert(param:add_table(KEY, PFX, 8))
local EN     = add_p("ENABLE", 1, 1)    -- 1: Enable driver, 0: Disable
local POLES  = add_p("POLES",  2, 14)   -- Motor pole count (14 -> eRPM / 7; 2 = raw RPM)
local OFS    = add_p("OFS",    3, 0)    -- Starting ArduPilot ESC index (0 = Motor 1 & 2)
local LOG_EN = add_p("LOG",    4, 1)    -- 1: Save all valid frames to SD DataFlash 'HW26'
local DBG_MS = add_p("GCS_MS", 5, 0)    -- Console debug interval ms (0 = silent)
local CRC_EN = add_p("CRC",    6, 1)    -- 1: Enforce CRC-16/MODBUS check
local TX_MS  = add_p("TX_MS",  7, 20)   -- Min interval ms between TUNNEL packets per ESC (20 = 50 Hz max)
local CHAN   = add_p("CHAN",   8, 1)    -- MAVLink channel for TELEM2 (1 if SERIAL1 is ESC; 2 if SERIAL1 is MAVLink)

if EN:get() ~= 1 then return end

mavlink.init(1, 10)

local CRC_TBL = {}
local crc_init_idx = 0

local function build_crc_chunk()
  local stop = crc_init_idx + 63
  for i = crc_init_idx, stop do
    local c = i
    for _ = 1, 8 do
      if (c & 1) ~= 0 then
        c = (c >> 1) ~ 0xA001
      else
        c = c >> 1
      end
    end
    CRC_TBL[i + 1] = c
  end
  crc_init_idx = stop + 1
end

local function crc16_modbus(b)
  local crc = 0xFFFF
  for i = 0, 29 do
    crc = (crc >> 8) ~ CRC_TBL[((crc ~ b[i]) & 0xFF) + 1]
  end
  return crc
end

local chs = {}
for i = 0, 1 do
  local u = serial:find_serial(i)
  if u then
    u:begin(115200)
    u:set_flow_control(0)
    chs[#chs + 1] = {
      u = u, id = i, st = 0, b = {}, idx = 0,
      ok = 0, crc_err = 0, pad_err = 0, tx_busy = 0, bytes = 0,
      last_tx_ms = uint32_t(0), last_dbg_ms = uint32_t(0), last_bytes = 0,
      last_line = "waiting for ESC...",
      td = ESCTelemetryData()
    }
  end
end

if #chs == 0 then return end

local PAD_ZERO_109 = rep("\0", 109)
local TUNNEL_MAGIC = 0x4857

local function validate_and_decode(c)
  local b = c.b

  if b[2] ~= 0x00 or b[3] ~= 0x03 then
    c.pad_err = c.pad_err + 1
    c.last_line = fmt("BAD_FN:%02X%02X", b[2], b[3])
    return
  end

  for i = 20, 29 do
    if b[i] ~= 0xFF then
      c.pad_err = c.pad_err + 1
      c.last_line = fmt("BAD_PAD[%d]:%02X", i, b[i])
      return
    end
  end

  local pkt_crc = b[30] + b[31] * 256
  if CRC_EN:get() == 1 then
    local calc_crc = crc16_modbus(b)
    if calc_crc ~= pkt_crc then
      c.crc_err = c.crc_err + 1
      c.last_line = fmt("CRC_ERR(pkt:%04X calc:%04X)", pkt_crc, calc_crc)
      return
    end
  end

  local fn   = b[2] * 256 + b[3]
  local ser  = b[4] + b[5] * 256 + b[6] * 65536 + b[7] * 16777216
  local st   = b[8]
  local gin  = b[9]
  local gout = b[10]
  local mot  = b[11]
  local rsv  = b[12]
  local rrpm = b[13] + b[14] * 256
  local v10  = b[15] + b[16] * 256
  local a10  = b[17] + b[18] * 256
  local tmp  = b[19]

  local volt = v10 * 0.1
  local amp  = a10 * 0.1
  local p = POLES:get()
  if p < 2 then p = 2 end
  local rpm = floor(rrpm / (p * 0.5) * 10)
  local slot = OFS:get() + c.id

  c.td:voltage(volt)
  c.td:current(amp)
  c.td:temperature_cdeg(tmp * 100)
  upd_rpm(esc_telem, slot, rpm, 0)
  upd_telem(esc_telem, slot, c.td, 0x0D)

  -- Atomic 19-byte TUNNEL packet; advance timer only if TX ring buffer accepted the frame
  local now = millis()
  local tx_iv = TX_MS:get()
  if tx_iv <= 0 or (now - c.last_tx_ms >= uint32_t(tx_iv)) then
    local raw19 = pack("<BIHHHBBBBBBH", c.id, ser, v10, a10, rpm, tmp, st, gin, gout, mot, rsv, pkt_crc)
    if mavlink.send_chan(CHAN:get(), 385, pack("<HBBBc128", TUNNEL_MAGIC, 0, 0, 19, raw19 .. PAD_ZERO_109)) then
      c.last_tx_ms = now
    else
      c.tx_busy = c.tx_busy + 1
    end
  end

  if LOG_EN:get() == 1 then
    logger.write(
      "HW26",
      "I,Fn,Ser,St,TIn,TOut,Mot,Rsv,Cur,RPM,Vlt,Tmp,CRC",
      "BHIBBBBBfHfBH",
      "#---%%--AqvO-",
      "--------0000-",
      slot, fn, ser, st, gin, gout, mot, rsv, amp, rpm, volt, tmp, pkt_crc
    )
  end

  c.ok = c.ok + 1
  c.last_line = fmt(
    "ESC%d[%02X%02X%02X%02X] M:%d %.1fV %.1fA %dRPM %dC T:%d/%d%% S:%02X",
    c.id + 1, b[4], b[5], b[6], b[7], mot, volt, amp, rpm, tmp, gin, gout, st
  )
end

local function poll(c)
  for _ = 1, 96 do
    local v = c.u:read()
    if v < 0 then break end
    c.bytes = c.bytes + 1

    if c.st == 0 then
      if v == 0xFE then
        c.b[0] = v
        c.st = 1
      end
    elseif c.st == 1 then
      if v == 0x01 then
        c.b[1] = v
        c.idx = 2
        c.st = 2
      elseif v == 0xFE then
        c.b[0] = v
      else
        c.st = 0
      end
    else
      c.b[c.idx] = v
      c.idx = c.idx + 1
      if c.idx >= 32 then
        validate_and_decode(c)
        c.st = 0
      end
    end
  end

  local now, iv = millis(), DBG_MS:get()
  if iv > 0 and (now - c.last_dbg_ms >= uint32_t(iv)) then
    local dt_s = (now - c.last_dbg_ms):tofloat() * 0.001
    local bps = floor((c.bytes - c.last_bytes) / dt_s)
    c.last_dbg_ms = now
    c.last_bytes = c.bytes
    gcs:send_text(6, fmt("%s | OK:%d CRC:%d PAD:%d BUSY:%d (%dB/s)",
      c.last_line, c.ok, c.crc_err, c.pad_err, c.tx_busy, bps))
  end
end

local function update()
  if EN:get() ~= 1 then return update, 500 end
  if crc_init_idx < 256 then
    build_crc_chunk()
    return update, 5
  end
  for i = 1, #chs do
    poll(chs[i])
  end
  return update, 5
end

return update, 5