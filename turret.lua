-- ============================================================================
-- turret.lua (v1) — Compact Hybrid Autocannon Turret (3 Lidars + Plane Radar)
--                   + Nickname Whitelist (Lidar ID verification before firing!)
--                   + Ballistic Lead & Gravity Compensation
--                   + Failsafe Auto-Ceasefire on Exit
--
-- Exact Connections on Electrical Computer (CCE):
--   right    : Auto Yaw Controller (Create: Radar)
--   top      : Auto Pitch Controller (Create: Radar)
--   Signal 1 : Fire Controller (Create: Radar)
--   Signal 2 : Center Lidar (forward)
--   Signal 3 : Left Lidar (left of cannon)
--   Signal 4 : Right Lidar (right of cannon)
--   Signal 5 : Aviation Radar (Plane Radar, forward)
--
-- CLI Usage:
--   turret                   -- run turret
--   turret pos <x> <y> <z>   -- save turret cannon mount coords (if no radar)
--   turret add <nickname>    -- add player to whitelist
--   turret del <nickname>    -- remove player from whitelist
--   turret list              -- show whitelist
--
-- In-Run Controls:
--   [F]       Toggle SAFE / ARMED (fire enable)
--   [W]       Add nearest Lidar-spotted player to whitelist
--   [I]       Invert Pitch sign (+1 / -1) if aiming opposite vertically
--   [Up/Down] Adjust Mount Y offset +-0.5 block live
--   [X]       Emergency stop (cease fire)
-- ============================================================================

local FIRE_PIN        = 1
local LIDAR_PINS      = { 2, 3, 4 } -- Center, Left, Right
local RADAR_PIN       = 5
local YAW_SIDE        = "right"
local PITCH_SIDE      = "top"

-- Cannon mount offset relative to Aviation Radar block
-- (Aviation Radar is 1 block to the right (+X) and ~2 blocks below the barrel pivot)
local MOUNT_OFF_X     = -1.0
local MOUNT_OFF_Y     = 2.0
local MOUNT_OFF_Z     = 0.0
local YAW_OFFSET_DEG  = 180.0 -- Create: Radar 0 deg = South (+Z)

-- Autocannon ballistics & lead prediction (real CBC autocannon: ~75 m/s, low gravity ~2.0 m/s^2!)
local MUZZLE_SPEED    = 75.0 -- CBC autocannon projectile speed (~3.75 blocks/tick)
local GRAVITY         = 2.0  -- real CBC autocannon gravity (~0.005 blocks/tick^2)
local LEAD_LATENCY    = 0.10 -- compensates sensor + fire-controller tick latency
local PITCH_SIGN      = 1.0  -- toggle live with [I] if pitch is inverted
local TARGET_AIM_Y    = 1.05 -- aim at player chest height (feet + 1.05)
local AIM_TOL_DEG     = 5.0  -- fire when barrel is within +-5 deg of target
local MIN_PITCH_DEG   = -45.0
local MAX_PITCH_DEG   = 75.0
local LIDAR_TTL       = 1.4
local WHITELIST_FILE  = "whitelist.txt"
local POS_FILE        = "turret_pos.txt"

-- ---------- Whitelist Management ----------
local whitelist = {} -- lower(name) -> originalName

local function loadWhitelist()
  whitelist = {}
  if not fs.exists(WHITELIST_FILE) then return end
  local f = fs.open(WHITELIST_FILE, "r")
  if not f then return end
  while true do
    local line = f.readLine()
    if not line then break end
    local clean = line:match("^%s*(.-)%s*$")
    if clean ~= "" then
      whitelist[string.lower(clean)] = clean
    end
  end
  f.close()
end

local function saveWhitelist()
  local f = fs.open(WHITELIST_FILE, "w")
  if not f then return end
  for _, orig in pairs(whitelist) do
    f.writeLine(orig)
  end
  f.close()
end

local function whitelistCount()
  local n = 0
  for _ in pairs(whitelist) do n = n + 1 end
  return n
end

local function isWhitelisted(name)
  if not name or name == "" then return false end
  return whitelist[string.lower(tostring(name))] ~= nil
end

loadWhitelist()

-- Handle CLI subcommands: turret pos / add / del / list
local args = { ... }
if args[1] == "pos" and tonumber(args[2]) and tonumber(args[3]) and tonumber(args[4]) then
  local f = fs.open(POS_FILE, "w")
  if f then
    f.writeLine(string.format("%s %s %s", args[2], args[3], args[4]))
    f.close()
  end
  print(("Saved turret pos: X=%s Y=%s Z=%s"):format(args[2], args[3], args[4]))
  return
elseif args[1] == "add" and args[2] then
  whitelist[string.lower(args[2])] = args[2]
  saveWhitelist()
  print("Added to whitelist: " .. args[2])
  return
elseif args[1] == "del" and args[2] then
  whitelist[string.lower(args[2])] = nil
  saveWhitelist()
  print("Removed from whitelist: " .. args[2])
  return
elseif args[1] == "list" then
  print("=== WHITELIST ===")
  local c = 0
  for _, orig in pairs(whitelist) do
    print(" - " .. orig)
    c = c + 1
  end
  if c == 0 then print(" (empty)") end
  return
end

-- ---------- Peripherals ----------
local yawCtrl   = peripheral.wrap(YAW_SIDE)
local pitchCtrl = peripheral.wrap(PITCH_SIDE)
if not yawCtrl or not yawCtrl.setAngle then
  error("Auto Yaw Controller not found on '" .. YAW_SIDE .. "'!")
end
if not pitchCtrl or not pitchCtrl.setAngle then
  error("Auto Pitch Controller not found on '" .. PITCH_SIDE .. "'!")
end
if not cee then
  error("Missing 'cee' API (Electrical Computer required).")
end

local fireCtrl = (cee.hasPeripheral(FIRE_PIN) and cee.getPeripheral(FIRE_PIN))
              or peripheral.find("create_radar:fire_controller")

-- Auto-detect Aviation Radar on RADAR_PIN or any other pin 1..11
local radar = cee.hasPeripheral(RADAR_PIN) and cee.getPeripheral(RADAR_PIN) or nil
if not radar then
  for pin = 1, 11 do
    if cee.hasPeripheral(pin) then
      local p = cee.getPeripheral(pin)
      if p and p.getTracks then
        radar = p
        break
      end
    end
  end
end

local lidars = {}
for _, pin in ipairs(LIDAR_PINS) do
  if cee.hasPeripheral(pin) then
    local l = cee.getPeripheral(pin)
    if l and l.scan then
      lidars[#lidars + 1] = { pin = pin, p = l }
    end
  end
end

if #lidars == 0 then
  error("No Lidars found on Signal pins 2, 3, 4!")
end

-- Read turret world position: 1) Aviation Radar, 2) saved turret_pos.txt, 3) GPS
local turretPos = nil
if radar and radar.getPosition then
  local okP, rp = pcall(radar.getPosition)
  if okP and type(rp) == "table" and rp.x then
    turretPos = {
      x = rp.x + MOUNT_OFF_X,
      y = rp.y + MOUNT_OFF_Y,
      z = rp.z + MOUNT_OFF_Z,
    }
  end
end
if not turretPos and fs.exists(POS_FILE) then
  local f = fs.open(POS_FILE, "r")
  if f then
    local line = f.readLine() or ""
    f.close()
    local sx, sy, sz = line:match("(%S+)%s+(%S+)%s+(%S+)")
    if tonumber(sx) and tonumber(sy) and tonumber(sz) then
      turretPos = { x = tonumber(sx), y = tonumber(sy), z = tonumber(sz) }
    end
  end
end
if not turretPos and gps then
  local gx, gy, gz = gps.locate(1.0)
  if gx then turretPos = { x = gx, y = gy + 1.0, z = gz } end
end
if not turretPos then
  turretPos = { x = 0, y = 4, z = 0 }
end

local function ceaseFire()
  if not fireCtrl then return end
  if fireCtrl.fireOff then pcall(fireCtrl.fireOff)
  elseif fireCtrl.setPowered then pcall(fireCtrl.setPowered, false) end
end

local function openFire()
  if not fireCtrl then return end
  if fireCtrl.keepFiring then pcall(fireCtrl.keepFiring)
  elseif fireCtrl.fireOn then pcall(fireCtrl.fireOn)
  elseif fireCtrl.setPowered then pcall(fireCtrl.setPowered, true) end
end

ceaseFire()

-- ---------- Logger (turret.log) ----------
local logFile = fs.open("turret.log", "w")
local function logLine(s)
  if logFile then
    logFile.writeLine(s)
    logFile.flush()
  end
end

-- Dump ALL adjacent sides and CEE pins 1..11 for full diagnostics
local adjInfo = {}
for _, side in ipairs(peripheral.getNames()) do
  adjInfo[#adjInfo + 1] = side .. "=" .. tostring(peripheral.getType(side))
end
logLine("ADJACENT: " .. table.concat(adjInfo, ", "))
if cee then
  local pinInfo = {}
  for pin = 1, 11 do
    local okH, has = pcall(cee.hasPeripheral, pin)
    if okH and has then
      local okT, pt = pcall(cee.getPeripheralType, pin)
      pinInfo[#pinInfo + 1] = ("pin%d=%s"):format(pin, tostring(pt))
    end
  end
  logLine("CEE_PINS: " .. table.concat(pinInfo, ", "))
end

local function listMethods(p)
  if type(p) ~= "table" then return "nil" end
  local m = {}
  for k, _ in pairs(p) do m[#m + 1] = tostring(k) end
  table.sort(m)
  return table.concat(m, ",")
end

logLine("YAW_M: " .. listMethods(yawCtrl))
logLine("PITCH_M: " .. listMethods(pitchCtrl))
logLine("FIRE_M: " .. listMethods(fireCtrl))
logLine("RADAR_M: " .. listMethods(radar))
logLine(string.format("=== TURRET v1-DIAG | pos=(%.1f,%.1f,%.1f) | lidars=%d | radar=%s | fire=%s | wl=%d ===",
  turretPos.x, turretPos.y, turretPos.z, #lidars,
  radar and "OK" or "NO", fireCtrl and "OK" or "NO", whitelistCount()))

-- ---------- Math & Ballistics ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

local function wrap360(deg)
  deg = deg % 360.0
  if deg < 0 then deg = deg + 360.0 end
  return deg
end

local function angleDiff(a, b)
  local d = (a - b + 180.0) % 360.0 - 180.0
  return d
end

local function computeBallisticAim(tx, ty, tz, vx, vy, vz)
  -- Three-pass iterative ballistic lead + latency + gravity drop for CBC autocannon
  local px, py, pz = tx, ty + TARGET_AIM_Y, tz
  local dx, dy, dz, hDist, dist
  for _ = 1, 3 do
    dx = px - turretPos.x
    dy = py - turretPos.y
    dz = pz - turretPos.z
    hDist = math.sqrt(dx*dx + dz*dz)
    dist  = math.sqrt(hDist*hDist + dy*dy)
    local flightT = dist / MUZZLE_SPEED
    local leadT   = flightT + LEAD_LATENCY
    px = tx + (vx or 0) * leadT
    py = (ty + TARGET_AIM_Y) + (vy or 0) * leadT + 0.5 * GRAVITY * flightT * flightT
    pz = tz + (vz or 0) * leadT
  end

  dx = px - turretPos.x
  dy = py - turretPos.y
  dz = pz - turretPos.z
  hDist = math.max(0.1, math.sqrt(dx*dx + dz*dz))

  -- Exact Create: Radar AutoYawController convention
  local yawDeg   = wrap360(math.deg(math.atan2(dz, dx)) + 90.0 + YAW_OFFSET_DEG)
  local pitchDeg = clamp(PITCH_SIGN * math.deg(math.atan2(dy, hDist)), MIN_PITCH_DEG, MAX_PITCH_DEG)
  return yawDeg, pitchDeg, math.sqrt(hDist*hDist + dy*dy)
end

-- ---------- Shared State ----------
local state = {
  running       = true,
  armed         = (whitelistCount() > 0), -- starts SAFE if whitelist is empty so it won't shoot you!
  mode          = "IDLE",                 -- "IDLE" | "TRACK_RADAR" | "ENGAGE_LIDAR"
  firing        = false,
  lidarPlayers  = {},                     -- name -> { name, x, y, z, vx, vy, vz, seenAt, dist }
  radarPlayers  = {},                     -- list of { id, x, y, z, vx, vy, vz, dist, friendly }
  safeRadarIds  = {},                     -- radarId -> expiresAt (matched to a whitelisted player)
  activeTarget  = nil,
  cmdYaw        = 0.0,
  cmdPitch      = 0.0,
  curYaw        = 0.0,
  curPitch      = 0.0,
  lidarScans    = 0,
  lidarErr      = "",
  radarTracksN  = 0,
  radarErr      = "",
  aimErr        = "",
  lastMsg       = (whitelistCount() == 0) and "Whitelist empty -> SAFE! Press [W] then [F]" or "Ready",
}

-- ---------- Coroutine 1: Ultra-Fast 3-Lidar Player Scanner ----------
local function lidarLoop()
  local idx = 1
  while state.running do
    local entry = lidars[idx]
    idx = (idx % #lidars) + 1
    if entry and entry.p then
      local ok, hits = pcall(entry.p.scan, {
        range      = 64.0,
        angle      = 90.0,
        rays       = 256, -- 2x faster scan cadence for rapid tracking!
        players    = true,
        entities   = false,
        blocks     = true,
        fluids     = false,
        nonSolid   = false,
        seeThrough = false,
        blockState = false,
        ownShip    = false,
      })
      if not ok then
        state.lidarErr = "pin" .. entry.pin .. ":" .. tostring(hits)
      elseif type(hits) == "table" then
        state.lidarScans = state.lidarScans + 1
        local now = os.clock()
        local seenThisScan = {}
        for i = 1, #hits do
          local h = hits[i]
          if h.entity and h.entity.position then
            local et = string.lower(tostring(h.entity.type or ""))
            if tostring(h.type or "") == "player" or et == "minecraft:player" then
              local name = tostring(h.entity.name or "")
              if name ~= "" and not seenThisScan[name] then
                seenThisScan[name] = true
                local ep = h.entity.position
                local ex, ey, ez = ep.x or 0, ep.y or 0, ep.z or 0
                local prev = state.lidarPlayers[name]
                local vx, vy, vz = 0, 0, 0
                if prev then
                  local dt = now - prev.seenAt
                  if dt > 0.04 and dt < 1.2 then
                    local rawVx = clamp((ex - prev.x) / dt, -35, 35)
                    local rawVy = clamp((ey - prev.y) / dt, -25, 25)
                    local rawVz = clamp((ez - prev.z) / dt, -35, 35)
                    vx = prev.vx * 0.25 + rawVx * 0.75
                    vy = prev.vy * 0.25 + rawVy * 0.75
                    vz = prev.vz * 0.25 + rawVz * 0.75
                  end
                end
                local dx, dy, dz = ex - turretPos.x, ey - turretPos.y, ez - turretPos.z
                state.lidarPlayers[name] = {
                  name   = name,
                  x      = ex, y = ey, z = ez,
                  vx     = vx, vy = vy, vz = vz,
                  dist   = math.sqrt(dx*dx + dy*dy + dz*dz),
                  seenAt = now,
                }
              end
            end
          end
        end
      end
    end
    sleep(0.05)
  end
end

-- ---------- Coroutine 2: Fast 20 Hz Aviation Radar Scanner ----------
local function radarLoop()
  while state.running do
    if radar and radar.getTracks then
      local ok, tracks = pcall(radar.getTracks)
      if not ok then
        state.radarErr = tostring(tracks)
      elseif type(tracks) == "table" then
        state.radarTracksN = #tracks
        local list = {}
        for _, t in ipairs(tracks) do
          local cat = string.upper(tostring(t.category or ""))
          local et  = string.lower(tostring(t.entityType or ""))
          if (cat == "PLAYER" or et == "minecraft:player") and t.position then
            local tx, ty, tz = t.position.x or 0, t.position.y or 0, t.position.z or 0
            local dx, dy, dz = tx - turretPos.x, ty - turretPos.y, tz - turretPos.z
            list[#list + 1] = {
              id       = tostring(t.id or ""),
              x        = tx, y = ty, z = tz,
              vx       = t.velocity and (t.velocity.x or 0) or 0,
              vy       = t.velocity and (t.velocity.y or 0) or 0,
              vz       = t.velocity and (t.velocity.z or 0) or 0,
              dist     = math.sqrt(dx*dx + dy*dy + dz*dz),
              friendly = (t.friendly == true),
            }
          end
        end
        table.sort(list, function(a, b) return a.dist < b.dist end)
        state.radarPlayers = list
      end
    end
    sleep(0.05)
  end
end

-- ---------- Coroutine 3: Hybrid Target Selection, Aiming & Fire Control ----------
local function controlLoop()
  local tick = 0
  while state.running do
    tick = tick + 1
    local now = os.clock()

    -- Prune stale Lidar players & tag matching radar IDs for whitelisted players
    local bestHostileLidar = nil
    for name, lp in pairs(state.lidarPlayers) do
      if (now - lp.seenAt) > LIDAR_TTL then
        state.lidarPlayers[name] = nil
      else
        if isWhitelisted(name) then
          -- Remember matching radar ID as safe for 4 seconds so radar doesn't track whitelisted friends!
          for _, rp in ipairs(state.radarPlayers) do
            local dx, dz = rp.x - lp.x, rp.z - lp.z
            if (dx*dx + dz*dz) < 16.0 and rp.id ~= "" then
              state.safeRadarIds[rp.id] = now + 4.0
            end
          end
        else
          -- Enrich Lidar player with exact Aviation Radar velocity if nearby
          for _, rp in ipairs(state.radarPlayers) do
            local dx, dz = rp.x - lp.x, rp.z - lp.z
            if (dx*dx + dz*dz) < 16.0 then
              lp.vx, lp.vy, lp.vz = rp.vx, rp.vy, rp.vz
              break
            end
          end
          if not bestHostileLidar or lp.dist < bestHostileLidar.dist then
            bestHostileLidar = lp
          end
        end
      end
    end

    -- Priority 1: Hostile player confirmed by Lidar -> 20 Hz Smooth Extrapolated AIM + FIRE!
    if bestHostileLidar then
      state.mode = "ENGAGE_LIDAR"
      state.activeTarget = bestHostileLidar
      -- Smoothly extrapolate target position between Lidar scans!
      local age = math.min(0.45, math.max(0.0, now - bestHostileLidar.seenAt))
      local estX = bestHostileLidar.x + bestHostileLidar.vx * age
      local estY = bestHostileLidar.y + bestHostileLidar.vy * age
      local estZ = bestHostileLidar.z + bestHostileLidar.vz * age
      local yDeg, pDeg = computeBallisticAim(
        estX, estY, estZ,
        bestHostileLidar.vx, bestHostileLidar.vy, bestHostileLidar.vz
      )
      state.cmdYaw, state.cmdPitch = yDeg, pDeg
      local okSY, errSY = pcall(yawCtrl.setAngle, yDeg)
      local okSP, errSP = pcall(pitchCtrl.setAngle, pDeg)
      if not okSY then state.aimErr = "Y:" .. tostring(errSY) end
      if not okSP then state.aimErr = "P:" .. tostring(errSP) end

      local okY, curY = pcall(yawCtrl.getAngle)
      local okP, curP = pcall(pitchCtrl.getAngle)
      state.curYaw   = (okY and type(curY) == "number") and curY or yDeg
      state.curPitch = (okP and type(curP) == "number") and curP or pDeg

      local errY = math.abs(angleDiff(yDeg, state.curYaw))
      local errP = math.abs(pDeg - state.curPitch)

      if state.armed and errY <= AIM_TOL_DEG and errP <= AIM_TOL_DEG then
        openFire()
        state.firing = true
      else
        ceaseFire()
        state.firing = false
      end

    else
      -- Priority 2: No hostile on Lidar -> Track closest unverified Aviation Radar player (NO FIRE!)
      ceaseFire()
      state.firing = false

      local bestRadar = nil
      for _, rp in ipairs(state.radarPlayers) do
        local safeUntil = state.safeRadarIds[rp.id]
        local isSafeId = safeUntil and (now < safeUntil)
        if not rp.friendly and not isSafeId then
          bestRadar = rp
          break
        end
      end

      if bestRadar then
        state.mode = "TRACK_RADAR"
        state.activeTarget = bestRadar
        local yDeg, pDeg = computeBallisticAim(
          bestRadar.x, bestRadar.y, bestRadar.z,
          bestRadar.vx, bestRadar.vy, bestRadar.vz
        )
        state.cmdYaw, state.cmdPitch = yDeg, pDeg
        local okSY, errSY = pcall(yawCtrl.setAngle, yDeg)
        local okSP, errSP = pcall(pitchCtrl.setAngle, pDeg)
        if not okSY then state.aimErr = "Y:" .. tostring(errSY) end
        if not okSP then state.aimErr = "P:" .. tostring(errSP) end

        local okY, curY = pcall(yawCtrl.getAngle)
        local okP, curP = pcall(pitchCtrl.getAngle)
        state.curYaw   = (okY and type(curY) == "number") and curY or yDeg
        state.curPitch = (okP and type(curP) == "number") and curP or pDeg
      else
        state.mode = "IDLE"
        state.activeTarget = nil
      end
    end

    -- Full diagnostic log (every 4 ticks = 5 Hz, up to 800 ticks)
    if tick <= 800 and tick % 4 == 0 then
      local lpNames = {}
      for nm, lp in pairs(state.lidarPlayers) do
        lpNames[#lpNames + 1] = string.format("%s(%.1f,%.1f,%.1f v=%.1f,%.1f)", nm, lp.x, lp.y, lp.z, lp.vx, lp.vz)
      end
      local tStr = "none"
      if state.activeTarget then
        local t = state.activeTarget
        tStr = string.format("%s@(%.1f,%.1f,%.1f) d=%.1f",
          t.name or ("R:" .. tostring(t.id):sub(1, 6)), t.x, t.y, t.z, t.dist or 0)
      end
      logLine(string.format(
        "t=%03d mode=%-12s arm=%s fire=%s | Y=%.1f/%.1f P=%.1f/%.1f | lScans=%d lPl=[%s] | rAll=%d rPl=%d | tgt=%s | err=[L:%s R:%s A:%s]",
        tick, state.mode, state.armed and "1" or "0", state.firing and "1" or "0",
        state.curYaw, state.cmdYaw, state.curPitch, state.cmdPitch,
        state.lidarScans, table.concat(lpNames, ";"),
        state.radarTracksN, #state.radarPlayers,
        tStr, state.lidarErr, state.radarErr, state.aimErr
      ))
    end

    -- Terminal UI (2 Hz so aiming loop stays blazing fast at 20 Hz!)
    if tick % 10 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HYBRID AUTOCANNON TURRET v3 ===")
      print(("Safety: %-6s | Mode: %s"):format(state.armed and "ARMED" or "SAFE", state.mode))
      print(("Lidars: %d | Radar: %s | WL: %d"):format(#lidars, radar and "OK" or "NO", whitelistCount()))
      print(("Mount: %.1f, %.1f, %.1f | PSign:%+.0f"):format(turretPos.x, turretPos.y, turretPos.z, PITCH_SIGN))
      print("-----------------------------------")
      if state.activeTarget then
        local t = state.activeTarget
        local who = t.name and ("PLAYER " .. t.name) or ("RADAR_ID " .. tostring(t.id):sub(1, 8))
        print(("Target: %s (%.1fm)"):format(who, t.dist or 0))
        print(("Aim: Y=%.1f/%.1f P=%.1f/%.1f"):format(state.curYaw, state.cmdYaw, state.curPitch, state.cmdPitch))
        print(("Fire: %s"):format(state.firing and "FIRING!" or (state.mode == "TRACK_RADAR" and "HOLD (WAIT LIDAR ID)" or "HOLD")))
      else
        print("Target: scanning...")
      end
      print("")
      print("Info: " .. state.lastMsg:sub(1, 42))
      print("[F]Arm [W]WL [I]InvP [Up/Dn]Y [X]Stop")
    end

    sleep(0.05)
  end
end

-- ---------- Coroutine 4: Keyboard Controls ----------
local function keyLoop()
  while state.running do
    local _, key = os.pullEvent("key")
    if key == keys.x then
      state.running = false
      break
    elseif key == keys.f then
      state.armed = not state.armed
      if not state.armed then ceaseFire() end
      state.lastMsg = state.armed and "WEAPON ARMED!" or "WEAPON SAFE"
      logLine("SAFETY -> " .. (state.armed and "ARMED" or "SAFE"))
    elseif key == keys.i then
      PITCH_SIGN = -PITCH_SIGN
      state.lastMsg = string.format("Pitch sign -> %+.0f", PITCH_SIGN)
      logLine("PITCH_SIGN -> " .. tostring(PITCH_SIGN))
    elseif key == keys.up then
      turretPos.y = turretPos.y + 0.5
      state.lastMsg = string.format("Mount Y -> %.1f", turretPos.y)
    elseif key == keys.down then
      turretPos.y = turretPos.y - 0.5
      state.lastMsg = string.format("Mount Y -> %.1f", turretPos.y)
    elseif key == keys.w then
      -- Find closest Lidar-spotted player and add to whitelist!
      local nearest = nil
      for _, lp in pairs(state.lidarPlayers) do
        if not nearest or lp.dist < nearest.dist then
          nearest = lp
        end
      end
      if nearest and nearest.name then
        whitelist[string.lower(nearest.name)] = nearest.name
        saveWhitelist()
        state.lastMsg = "Whitelisted: " .. nearest.name
        logLine("WHITELIST ADD: " .. nearest.name)
      else
        state.lastMsg = "Stand in front of a Lidar & press [W]"
      end
    end
  end
end

local ok, err = pcall(parallel.waitForAny, lidarLoop, radarLoop, controlLoop, keyLoop)
ceaseFire()
if logFile then logFile.close() end

term.setTextColor(colors.yellow)
print("\nTurret stopped (CEASE FIRE).")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
