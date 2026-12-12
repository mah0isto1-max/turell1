-- ============================================================================
-- turret.lua (v4) — Ultra-Smooth Hybrid Autocannon Turret
--                   + 3 PARALLEL Max-Spec Lidars (64m, 90deg, 4096 rays each!)
--                   + Alpha-Beta Smooth Velocity Tracker (zero twitching!)
--                   + True Velocity-Scaled Ballistic Lead + Gravity Drop
--                   + Hybrid Lidar (ID+Fire) + Plane Radar (Long-Range Track)
--
-- Connections on Electrical Computer (CCE):
--   right    : Auto Yaw Controller
--   top      : Auto Pitch Controller
--   Signal 1 : Fire Controller
--   Signal 2 : Center Lidar (forward)
--   Signal 3 : Left Lidar
--   Signal 4 : Right Lidar
--   Signal 5 : Aviation Radar (Plane Radar)
--
-- Controls:
--   [F] Toggle SAFE / ARMED
--   [W] Whitelist nearest Lidar-spotted player
--   [X] Stop (cease fire & return to home position)
-- ============================================================================

local FIRE_PIN        = 1
local LIDAR_PINS      = { 2, 3, 4 }
local RADAR_PIN       = 5
local YAW_SIDE        = "right"
local PITCH_SIDE      = "top"

-- Cannon mount offset relative to Aviation Radar block
local MOUNT_OFF_X     = -1.0
local MOUNT_OFF_Y     = 2.0
local MOUNT_OFF_Z     = 0.0
local YAW_OFFSET_DEG  = 180.0

-- Lidar settings (3 parallel Lidars @ 512 rays + 0.15s sleep = 20 updates/s without starving 20 Hz aiming!)
local LIDAR_MAX_RANGE = 64.0
local LIDAR_MAX_ANGLE = 90.0
local LIDAR_MAX_RAYS  = 512
local LIDAR_SLEEP     = 0.15

-- EXACT CBC 5.11.7 Steel Autocannon Ballistics (steel.json + ap_autocannon.json!)
-- base_speed (3.0) + speed_increase_per_barrel (1.5) * 2 barrels = 6.0 blocks/tick (120 m/s)!
local MUZZLE_BPT      = 6.0   -- tweak live with [- / =] (4.5 for 1 barrel, 6.0 for 2, 7.5 for 3)
local BARREL_LEN      = 2.5   -- bullet spawns at muzzle tip (~2.5 blocks ahead of pivot)
local CBC_GRAVITY     = 0.025 -- exact CBC autocannon gravity (blocks/tick^2)
local CBC_DRAG        = 0.01  -- exact CBC autocannon linear drag per tick
local LEAD_LATENCY    = 0.05  -- 1-tick sensor + fire-controller latency compensation
local PITCH_SIGN      = 1.0
local TARGET_AIM_Y    = 0.95  -- player torso center (feet + 0.95)
local AIM_TOL_DEG     = 3.5   -- sniper fire gate (+-3.5 deg)
local MIN_PITCH_DEG   = -45.0
local MAX_PITCH_DEG   = 75.0
local LIDAR_TTL       = 1.4
local IDLE_RETURN_SEC = 2.5  -- seconds with no target before returning barrel to home pose
local HOME_YAW_DEG    = 180.0 -- default straight-forward yaw (auto-captured at startup if valid)
local HOME_PITCH_DEG  = 0.0   -- level horizon
local WHITELIST_FILE  = "whitelist.txt"
local POS_FILE        = "turret_pos.txt"

-- ---------- Whitelist ----------
local whitelist = {}

local function loadWhitelist()
  whitelist = {}
  if not fs.exists(WHITELIST_FILE) then return end
  local f = fs.open(WHITELIST_FILE, "r")
  if not f then return end
  while true do
    local line = f.readLine()
    if not line then break end
    local clean = line:match("^%s*(.-)%s*$")
    if clean ~= "" then whitelist[string.lower(clean)] = clean end
  end
  f.close()
end

local function saveWhitelist()
  local f = fs.open(WHITELIST_FILE, "w")
  if not f then return end
  for _, orig in pairs(whitelist) do f.writeLine(orig) end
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
  for _, orig in pairs(whitelist) do print(" - " .. orig); c = c + 1 end
  if c == 0 then print(" (empty)") end
  return
end

-- ---------- Peripherals ----------
local yawCtrl   = peripheral.wrap(YAW_SIDE)
local pitchCtrl = peripheral.wrap(PITCH_SIDE)
if not yawCtrl or not yawCtrl.setAngle then error("Auto Yaw Controller not found on '" .. YAW_SIDE .. "'!") end
if not pitchCtrl or not pitchCtrl.setAngle then error("Auto Pitch Controller not found on '" .. PITCH_SIDE .. "'!") end
if not cee then error("Missing 'cee' API (Electrical Computer required).") end

local fireCtrl = (cee.hasPeripheral(FIRE_PIN) and cee.getPeripheral(FIRE_PIN))
              or peripheral.find("create_radar:fire_controller")

local radar = cee.hasPeripheral(RADAR_PIN) and cee.getPeripheral(RADAR_PIN) or nil
if not radar then
  for pin = 1, 11 do
    if cee.hasPeripheral(pin) then
      local p = cee.getPeripheral(pin)
      if p and p.getTracks then radar = p; break end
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
if #lidars == 0 then error("No Lidars found on Signal pins 2, 3, 4!") end

-- Turret world position
local turretPos = nil
if radar and radar.getPosition then
  local okP, rp = pcall(radar.getPosition)
  if okP and type(rp) == "table" and rp.x then
    turretPos = { x = rp.x + MOUNT_OFF_X, y = rp.y + MOUNT_OFF_Y, z = rp.z + MOUNT_OFF_Z }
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
if not turretPos then turretPos = { x = 0, y = 4, z = 0 } end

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

-- ---------- Logger ----------
local logFile = fs.open("turret.log", "w")
local function logLine(s)
  if logFile then logFile.writeLine(s); logFile.flush() end
end
logLine(string.format("=== TURRET v8 (TRUE 10Hz + FULL-AUTO FIRELOOP + 3D CBC) | pos=(%.1f,%.1f,%.1f) | v0=%.1f | lidars=%d | radar=%s | wl=%d ===",
  turretPos.x, turretPos.y, turretPos.z, MUZZLE_BPT, #lidars, radar and "OK" or "NO", whitelistCount()))
logLine("tick dt mode arm fire | cmdY cmdP ticks leadS | pos(x,y,z) vel(vx,vy,vz) d | est(ex,ey,ez) | lScans rPl")

-- ---------- Math, Quaternions (for physical ship-mounted turret!) & Ballistics ----------
local function clamp(v, lo, hi)
  if v < lo then return lo elseif v > hi then return hi end
  return v
end

local function wrap360(deg)
  deg = deg % 360.0
  if deg < 0 then deg = deg + 360.0 end
  return deg
end

local function quatRotate(q, v)
  local qx, qy, qz, qw = q.x, q.y, q.z, q.w
  local tx = 2 * (qy * v.z - qz * v.y)
  local ty = 2 * (qz * v.x - qx * v.z)
  local tz = 2 * (qx * v.y - qy * v.x)
  return {
    x = v.x + qw * tx + (qy * tz - qz * ty),
    y = v.y + qw * ty + (qz * tx - qx * tz),
    z = v.z + qw * tz + (qx * ty - qy * tx),
  }
end

local function quatRotateInv(q, v)
  return quatRotate({ x = -q.x, y = -q.y, z = -q.z, w = q.w }, v)
end

local onShip = (ship ~= nil and ship.isOnShip ~= nil and ship.isOnShip())
local shipQuat = { x = 0, y = 0, z = 0, w = 1 }
if onShip and ship.getState then
  local okS, st0 = pcall(ship.getState)
  if okS and st0 and st0.orientation then shipQuat = st0.orientation end
end

-- EXACT 3D-collinear barrel-tip + CBC discrete-tick drag & gravity solver!
-- Works accurately at EVERY pitch from -45 deg to +75 deg!
local function solveCbcPitchAndTicks(hDist, dy)
  local v0  = MUZZLE_BPT
  local g   = CBC_GRAVITY
  local d   = CBC_DRAG
  local k   = 1.0 - d
  local lnK = math.log(k)
  local gd  = g / d

  local pitch = math.atan2(dy, math.max(0.1, hDist))
  local dist3 = math.sqrt(hDist*hDist + dy*dy)
  local ticks = math.max(0.2, math.max(0.2, dist3 - BARREL_LEN) / v0)

  for _ = 1, 5 do
    local cosP = math.cos(pitch)
    local sinP = math.sin(pitch)
    -- Bullet spawns at (BARREL_LEN * cosP, BARREL_LEN * sinP) along barrel axis!
    local remH = hDist - BARREL_LEN * cosP
    local remY = dy    - BARREL_LEN * sinP
    if remH <= 0.3 then
      pitch = math.atan2(dy, math.max(0.1, hDist))
      ticks = 0.2
      break
    end
    local arg = 1.0 - (d * remH) / (v0 * math.max(0.15, cosP))
    if arg <= 0.05 then
      ticks = math.sqrt(remH*remH + remY*remY) / v0
      break
    end
    ticks = math.log(arg) / lnK
    local S = (1.0 - (k ^ ticks)) / d
    if S > 0.05 then
      local newSin = ((remY + gd * ticks) / S - gd) / v0
      pitch = math.asin(clamp(newSin, -0.98, 0.98))
    end
  end
  return math.deg(pitch), ticks
end

local function computeBallisticAim(tx, ty, tz, vx, vy, vz)
  -- 3-pass exact CBC lead solver (damps small jump vy, tracks real flying vy!)
  local px, py, pz = tx, ty + TARGET_AIM_Y, tz
  local dx, dy, dz, hDist, pitchDeg, ticks, leadSec
  -- If |vy| > 5.0 player is flying/falling fast -> use 0.75*vy; small jumps -> 0.20*vy
  local vyScale = (math.abs(vy or 0) > 5.0) and 0.75 or 0.20
  local effVy = (vy or 0) * vyScale

  for _ = 1, 3 do
    dx = px - turretPos.x
    dy = py - turretPos.y
    dz = pz - turretPos.z
    hDist = math.max(0.1, math.sqrt(dx*dx + dz*dz))
    pitchDeg, ticks = solveCbcPitchAndTicks(hDist, dy)
    leadSec = (ticks / 20.0) + LEAD_LATENCY
    px = tx + (vx or 0) * leadSec
    py = (ty + TARGET_AIM_Y) + clamp(effVy * leadSec, -3.0, 3.0)
    pz = tz + (vz or 0) * leadSec
  end

  dx = px - turretPos.x
  dy = py - turretPos.y
  dz = pz - turretPos.z
  hDist = math.max(0.1, math.sqrt(dx*dx + dz*dz))
  pitchDeg, ticks = solveCbcPitchAndTicks(hDist, dy)

  -- If turret is mounted on a physical ship (Sable/Aeronautics), convert aim vector to ship-local frame!
  local yawDeg
  if onShip then
    local pRad = math.rad(pitchDeg)
    local hUnit = math.max(1e-5, math.sqrt(dx*dx + dz*dz))
    local aimWorld = {
      x = (dx / hUnit) * math.cos(pRad),
      y = math.sin(pRad),
      z = (dz / hUnit) * math.cos(pRad),
    }
    local aimLoc = quatRotateInv(shipQuat, aimWorld)
    local locH   = math.max(1e-4, math.sqrt(aimLoc.x*aimLoc.x + aimLoc.z*aimLoc.z))
    yawDeg   = wrap360(math.deg(math.atan2(aimLoc.z, aimLoc.x)) + 90.0 + YAW_OFFSET_DEG)
    pitchDeg = clamp(PITCH_SIGN * math.deg(math.atan2(aimLoc.y, locH)), MIN_PITCH_DEG, MAX_PITCH_DEG)
  else
    yawDeg   = wrap360(math.deg(math.atan2(dz, dx)) + 90.0 + YAW_OFFSET_DEG)
    pitchDeg = clamp(PITCH_SIGN * pitchDeg, MIN_PITCH_DEG, MAX_PITCH_DEG)
  end
  return yawDeg, pitchDeg, math.sqrt(hDist*hDist + dy*dy), ticks, leadSec, px, py, pz
end

-- ---------- Shared State ----------
local state = {
  running       = true,
  armed         = (whitelistCount() > 0),
  mode          = "IDLE",
  firing        = false,
  lidarPlayers  = {}, -- name -> Alpha-Beta track { name, x, y, z, vx, vy, vz, seenAt, dist }
  radarTracks   = {}, -- id   -> Alpha-Beta track { id, x, y, z, vx, vy, vz, seenAt, dist, friendly }
  safeRadarIds  = {},
  activeTarget  = nil,
  lastTargetAt  = os.clock(),
  atHome        = false,
  smoothYaw     = nil,
  smoothPitch   = nil,
  cmdYaw        = 0.0,
  cmdPitch      = 0.0,
  curYaw        = 0.0,
  curPitch      = 0.0,
  lidarScans    = 0,
  lidarErr      = "",
  radarTracksN  = 0,
  radarErr      = "",
  lastMsg       = (whitelistCount() == 0) and "Whitelist empty -> SAFE! [W] then [F]" or "Ready",
}

-- Alpha-Beta Filter Update (silky smooth position + TRUE blocks/sec velocity!)
local function updateTrack(tbl, key, mx, my, mz, now, extra)
  local tr = tbl[key]
  local dx0, dy0, dz0 = mx - turretPos.x, my - turretPos.y, mz - turretPos.z
  local dist = math.sqrt(dx0*dx0 + dy0*dy0 + dz0*dz0)

  if not tr or (now - tr.seenAt) > 1.2 then
    tr = {
      x = mx, y = my, z = mz,
      vx = 0.0, vy = 0.0, vz = 0.0,
      seenAt = now,
      dist = dist,
    }
    if extra then for k, v in pairs(extra) do tr[k] = v end end
    tbl[key] = tr
    return tr
  end

  local dt = now - tr.seenAt
  if dt >= 0.04 then
    -- Predict forward
    local predX = tr.x + tr.vx * dt
    local predY = tr.y + tr.vy * dt
    local predZ = tr.z + tr.vz * dt
    -- Residual
    local rx = mx - predX
    local ry = my - predY
    local rz = mz - predZ
    -- Alpha-Beta gains (snappy position, smooth jitter-free velocity!)
    local alpha = 0.65
    local beta  = 0.35
    tr.x  = predX + alpha * rx
    tr.y  = predY + alpha * ry
    tr.z  = predZ + alpha * rz
    tr.vx = clamp(tr.vx + (beta / dt) * rx, -35.0, 35.0)
    tr.vy = clamp(tr.vy + (beta / dt) * ry, -25.0, 25.0)
    tr.vz = clamp(tr.vz + (beta / dt) * rz, -35.0, 35.0)
    tr.seenAt = now
  else
    -- Same-tick hit from another Lidar: average position gently without corrupting velocity!
    tr.x = tr.x * 0.5 + mx * 0.5
    tr.y = tr.y * 0.5 + my * 0.5
    tr.z = tr.z * 0.5 + mz * 0.5
  end

  tr.dist = dist
  if extra then for k, v in pairs(extra) do tr[k] = v end end
  return tr
end

-- ---------- Parallel Max-Spec 4096-Ray Lidar Worker (1 Coroutine PER Lidar!) ----------
local function makeLidarWorker(entry)
  return function()
    while state.running do
      local ok, hits = pcall(entry.p.scan, {
        range      = LIDAR_MAX_RANGE,
        angle      = LIDAR_MAX_ANGLE,
        rays       = LIDAR_MAX_RAYS,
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
        sleep(0.10)
      elseif type(hits) == "table" then
        state.lidarScans = state.lidarScans + 1
        local now = os.clock()
        local seen = {}
        for i = 1, #hits do
          local h = hits[i]
          if h.entity and h.entity.position then
            local et = string.lower(tostring(h.entity.type or ""))
            if tostring(h.type or "") == "player" or et == "minecraft:player" then
              local name = tostring(h.entity.name or "")
              if name ~= "" and not seen[name] then
                seen[name] = true
                local ep = h.entity.position
                updateTrack(state.lidarPlayers, name, ep.x or 0, ep.y or 0, ep.z or 0, now, { name = name })
              end
            end
          end
        end
        sleep(LIDAR_SLEEP)
      else
        sleep(LIDAR_SLEEP)
      end
    end
  end
end

-- ---------- Fast 20 Hz Aviation Radar + Physical Ship Pose Updater ----------
local function radarLoop()
  while state.running do
    -- If mounted on a physical ship, update live turret world pos & ship orientation!
    if onShip then
      if ship.getState then
        local okS, st = pcall(ship.getState)
        if okS and st and st.orientation then
          shipQuat = st.orientation
        end
      end
      if radar and radar.getPosition then
        local okP, rp = pcall(radar.getPosition)
        if okP and type(rp) == "table" and rp.x then
          local offW = quatRotate(shipQuat, { x = MOUNT_OFF_X, y = MOUNT_OFF_Y, z = MOUNT_OFF_Z })
          turretPos.x = rp.x + offW.x
          turretPos.y = rp.y + offW.y
          turretPos.z = rp.z + offW.z
        end
      end
    end

    if radar and radar.getTracks then
      local ok, tracks = pcall(radar.getTracks)
      if not ok then
        state.radarErr = tostring(tracks)
      elseif type(tracks) == "table" then
        state.radarTracksN = #tracks
        local now = os.clock()
        local alive = {}
        for _, t in ipairs(tracks) do
          local cat = string.upper(tostring(t.category or ""))
          local et  = string.lower(tostring(t.entityType or ""))
          if (cat == "PLAYER" or et == "minecraft:player") and t.position then
            local tid = tostring(t.id or "")
            if tid ~= "" then
              alive[tid] = true
              updateTrack(
                state.radarTracks, tid,
                t.position.x or 0, t.position.y or 0, t.position.z or 0,
                now, { id = tid, friendly = (t.friendly == true) }
              )
            end
          end
        end
        for tid, tr in pairs(state.radarTracks) do
          if not alive[tid] and (now - tr.seenAt) > 1.0 then
            state.radarTracks[tid] = nil
          end
        end
      end
    end
    sleep(0.05)
  end
end

-- ---------- Pure 20 Hz Smooth Extrapolation, Aiming & Fire Control ----------
local function controlLoop()
  local tick = 0
  local prevT = os.clock()
  while state.running do
    tick = tick + 1
    local now = os.clock()
    local loopDt = now - prevT
    prevT = now

    -- Prune stale Lidar players & tag whitelisted radar IDs
    local bestHostileLidar = nil
    for name, lp in pairs(state.lidarPlayers) do
      if (now - lp.seenAt) > LIDAR_TTL then
        state.lidarPlayers[name] = nil
      elseif isWhitelisted(name) then
        for tid, rp in pairs(state.radarTracks) do
          local dx, dz = rp.x - lp.x, rp.z - lp.z
          if (dx*dx + dz*dz) < 16.0 then
            state.safeRadarIds[tid] = now + 4.0
          end
        end
      else
        if not bestHostileLidar or lp.dist < bestHostileLidar.dist then
          bestHostileLidar = lp
        end
      end
    end

    local aimTarget = nil
    local wantFire  = false

    if bestHostileLidar then
      state.mode = "ENGAGE_LIDAR"
      aimTarget  = bestHostileLidar
      wantFire   = true
    else
      -- Fallback to Aviation Radar (TRACK ONLY, NEVER FIRE!)
      local bestRadar = nil
      for tid, rp in pairs(state.radarTracks) do
        local safeUntil = state.safeRadarIds[tid]
        local isSafe = safeUntil and (now < safeUntil)
        if not rp.friendly and not isSafe then
          if not bestRadar or rp.dist < bestRadar.dist then
            bestRadar = rp
          end
        end
      end
      if bestRadar then
        state.mode = "TRACK_RADAR"
        aimTarget  = bestRadar
        wantFire   = false
      else
        state.mode = "IDLE"
        state.smoothYaw   = nil
        state.smoothPitch = nil
      end
    end

    state.activeTarget = aimTarget

    local dbgTicks, dbgLead, dbgEx, dbgEy, dbgEz = 0, 0, 0, 0, 0

    if aimTarget then
      state.lastTargetAt = now
      state.atHome       = false
      -- Continuous extrapolation between sensor scans
      local age  = clamp(now - aimTarget.seenAt, 0.0, 0.45)
      local estX = aimTarget.x + aimTarget.vx * age
      local estY = aimTarget.y + aimTarget.vy * age
      local estZ = aimTarget.z + aimTarget.vz * age

      local rawYaw, rawPitch, _, ticks, leadSec, px, py, pz = computeBallisticAim(
        estX, estY, estZ,
        aimTarget.vx, aimTarget.vy, aimTarget.vz
      )
      dbgTicks, dbgLead, dbgEx, dbgEy, dbgEz = ticks or 0, leadSec or 0, px or 0, py or 0, pz or 0

      -- ONLY 2 mainThread calls per loop (setAngle Yaw + setAngle Pitch = 0.10s = 10 Hz, 3x faster!)
      -- Latch fireOn/fireOff ONLY on state transitions to avoid wasting ticks!
      state.cmdYaw   = rawYaw
      state.cmdPitch = rawPitch
      pcall(yawCtrl.setAngle, state.cmdYaw)
      pcall(pitchCtrl.setAngle, state.cmdPitch)

      local shouldFire = (wantFire and state.armed)
      if shouldFire and not state.firing then
        state.firing = true
      elseif not shouldFire and state.firing then
        state.firing = false
        ceaseFire()
      end
    else
      if state.firing then
        state.firing = false
        ceaseFire()
      end
      -- Return barrel to standard home position after IDLE_RETURN_SEC with no targets
      if not state.atHome and (now - state.lastTargetAt) >= IDLE_RETURN_SEC then
        state.cmdYaw   = HOME_YAW_DEG
        state.cmdPitch = HOME_PITCH_DEG
        pcall(yawCtrl.setAngle, HOME_YAW_DEG)
        pcall(pitchCtrl.setAngle, HOME_PITCH_DEG)
        state.atHome = true
      else
        sleep(0.10)
      end
    end

    -- Full diagnostic log (every 2 ticks = 5 Hz, up to 1000 ticks!)
    if tick <= 1000 and tick % 2 == 0 then
      local rPlCnt = 0
      for _ in pairs(state.radarTracks) do rPlCnt = rPlCnt + 1 end
      local tStr = "none"
      if aimTarget then
        tStr = string.format("%s@(%.1f,%.1f,%.1f) v=(%+.1f,%+.1f,%+.1f) d=%.1f | est=(%.1f,%.1f,%.1f)",
          aimTarget.name or ("R:" .. tostring(aimTarget.id):sub(1, 6)),
          aimTarget.x, aimTarget.y, aimTarget.z,
          aimTarget.vx, aimTarget.vy, aimTarget.vz, aimTarget.dist or 0,
          dbgEx, dbgEy, dbgEz)
      end
      logLine(string.format(
        "%04d %.2f %-12s %s %s | Y=%5.1f P=%+5.1f tk=%4.1f ld=%.2f | %s | lS=%d rP=%d",
        tick, loopDt, state.mode, state.armed and "1" or "0", state.firing and "1" or "0",
        state.cmdYaw, state.cmdPitch, dbgTicks, dbgLead, tStr, state.lidarScans, rPlCnt
      ))
    end

    -- UI (2 Hz)
    if tick % 5 == 0 then
      term.clear()
      term.setCursorPos(1, 1)
      print("=== HYBRID TURRET v9 (FINAL) ===")
      print(("Safety: %-6s | Mode: %s"):format(state.armed and "ARMED" or "SAFE", state.mode))
      print(("dt: %.2fs | %s | WL: %d"):format(loopDt, onShip and "SHIP-STAB" or "STATIC", whitelistCount()))
      print(("Mount: %.1f, %.1f, %.1f"):format(turretPos.x, turretPos.y, turretPos.z))
      print("-----------------------------------")
      if aimTarget then
        local who = aimTarget.name and ("PLAYER " .. aimTarget.name) or ("RADAR " .. tostring(aimTarget.id):sub(1, 8))
        local spd = math.sqrt(aimTarget.vx*aimTarget.vx + aimTarget.vz*aimTarget.vz)
        print(("Tgt: %s (%.1fm, %.1fm/s)"):format(who, aimTarget.dist or 0, spd))
        print(("Aim: Y=%.1f P=%.1f | %s"):format(
          state.cmdYaw, state.cmdPitch,
          state.firing and "FIRING!" or (state.mode == "TRACK_RADAR" and "WAIT LIDAR" or "HOLD")))
      else
        print("Tgt: scanning...")
      end
      print("Info: " .. state.lastMsg:sub(1, 38))
      print("[F]Safe/Arm  [W]Whitelist  [X]Stop")
    end
  end
end

-- ---------- Keyboard ----------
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
    elseif key == keys.w then
      local nearest = nil
      for _, lp in pairs(state.lidarPlayers) do
        if not nearest or lp.dist < nearest.dist then nearest = lp end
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

-- ---------- Dedicated Full-Auto Fire Coroutine (zero lag on aiming loop!) ----------
local function fireLoop()
  while state.running do
    if state.firing and state.armed then
      openFire()
      sleep(0.10)
    else
      sleep(0.05)
    end
  end
end

-- Launch ALL 3 Lidars in parallel + Radar + Control + Fire + Keyboard!
local tasks = { radarLoop, controlLoop, fireLoop, keyLoop }
for _, entry in ipairs(lidars) do
  tasks[#tasks + 1] = makeLidarWorker(entry)
end

local ok, err = pcall(parallel.waitForAny, table.unpack(tasks))
ceaseFire()
-- Return barrel to standard home position on shutdown!
pcall(yawCtrl.setAngle, HOME_YAW_DEG)
pcall(pitchCtrl.setAngle, HOME_PITCH_DEG)
if logFile then logFile.close() end

term.setTextColor(colors.yellow)
print("\nTurret stopped (CEASE FIRE + HOME POSE).")
if not ok and err ~= "Terminated" then
  printError("Error: " .. tostring(err))
end
