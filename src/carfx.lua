-- What a CSP car graphics script (extension/graphics.lua) draws and plays,
-- on top of carscript.lua's world (carfx.rs). Written from the public CSP Lua
-- SDK documentation; nothing of CSP's own code is here. A script's emitters,
-- mesh glows and sounds are written down each frame as one flat list of
-- numbers, each record led by its kind (carfx.rs `Frame::read`).

local HOST = ...
HOST.meshes, HOST.smokes, HOST.sounds, HOST.params = {}, {}, {}, {}

local out, n = {}, 0
local BIG = 4000
local function num(x)
  x = tonumber(x) or 0
  return (x ~= x or x > 1e9 or x < -1e9) and 0 or x
end
local function put(...)
  local k = select('#', ...)
  if n + k > BIG then return end
  local a = { ... }
  for i = 1, k do out[n + i] = num(a[i]) end
  n = n + k
end
-- a field of an object the script may have replaced with anything
local function part(v, a, b)
  if type(v) == 'table' then return v[a] or (b and v[b]) or 0 end
  return v
end
-- an rgbm's strength; an rgb has none
local function strength(c) return type(c) == 'table' and rawget(c, 'mult') or 1 end
local function xyz(v) return part(v, 'x', 'r'), part(v, 'y', 'g'), part(v, 'z', 'b') end
-- an object whose unknown methods do nothing and return it
local INERT = { __index = function(t, k)
  HOST.unknown['method ' .. tostring(k)] = true
  return function(self) return self end
end }

-- particles ------------------------------------------------------------------
local function emitter(defaults, emit, made)
  return function(p)
    local e = {}
    for k, v in pairs(defaults) do e[k] = v end
    if type(p) == 'table' then for k, v in pairs(p) do e[k] = v end end
    if made then made(e) end
    e.emit = emit
    return setmetatable(e, INERT)
  end
end
local GREY = rgbm(0.5, 0.5, 0.5, 0.5)
local nothing = emitter({}, function(self) return self end)
ac.Particles = {
  SmokeFlags = { FadeIn = 1, DisableCollisions = 256 },
  Flame = emitter({ color = GREY, size = 0.2, temperatureMultiplier = 1, flameIntensity = 0 }, function(e, pos, vel, amount)
    if num(amount) <= 0 then return end
    local r, g, b = xyz(e.color)
    local x, y, z = xyz(pos)
    local vx, vy, vz = xyz(vel)
    put(1, r, g, b, strength(e.color), e.size, e.temperatureMultiplier, e.flameIntensity, x, y, z, vx, vy, vz, amount)
  end),
  Smoke = emitter({ color = GREY, colorConsistency = 0.5, thickness = 1, life = 4, size = 0.2, spreadK = 1, growK = 1, targetYVelocity = 0, flags = 0 },
    function(e, pos, vel, amount)
      local id = rawget(e, 'id')
      if not id or num(amount) <= 0 then return end
      local x, y, z = xyz(pos)
      local vx, vy, vz = xyz(vel)
      put(2, id, x, y, z, vx, vy, vz, amount)
    end,
    function(e)
      local l = HOST.smokes
      if #l >= 16 then return end
      local r, g, b = xyz(e.color)
      e.id = #l
      l[#l + 1] = { num(r), num(g), num(b), num(strength(e.color)), num(e.thickness), num(e.life), num(e.size), num(e.spreadK),
        num(e.growK), num(e.targetYVelocity), num(e.flags) }
    end),
  Sparks = nothing,
  Detractor = nothing,
}

-- meshes: only their glow (ksEmissive) ----------------------------------------
function ac.findMeshes(filter)
  local l = HOST.meshes
  local r = { filter = type(filter) == 'string' and filter or '', unique = false, value = { 0, 0, 0 } }
  function r:ensureUniqueMaterials() self.unique = true return self end
  function r:setMaterialProperty(name, v)
    if name == 'ksEmissive' then
      local x, y, z = xyz(v)
      local m = strength(v)
      self.value = { x * m, y * m, z * m }
    end
    return self
  end
  -- (looked up afresh every frame: the same one again)
  for _, o in ipairs(l) do if o.filter == r.filter then return o end end
  if #l < 16 then l[#l + 1] = r end
  return setmetatable(r, INERT)
end
function ac.accessCarLight() return {} end

-- sounds ----------------------------------------------------------------------
local FWD, UP = vec3(0, 0, 1), vec3(0, 1, 0)
local function sound(ev)
  if type(ev) == 'table' then ev = ev.event end
  local a = { volume = 1, pitch = 1, cameraInteriorMultiplier = 0.25, cameraExteriorMultiplier = 1, cameraTrackMultiplier = 1,
    p = {}, starts = 0, on = false, pos = vec3(), dir = FWD, up = UP }
  function a:setPosition(pos, dir, up)
    self.pos, self.dir, self.up = pos and vec3(xyz(pos)) or self.pos, dir and vec3(xyz(dir)) or FWD, up and vec3(xyz(up)) or UP
    return self
  end
  function a:setParam(name, v)
    name = tostring(name)
    local l = HOST.params
    if not l[name] then
      if #l >= 64 then return self end
      l[#l + 1] = name
      l[name] = #l
    end
    self.p[l[name]] = num(v)
    return self
  end
  function a:start() self.on, self.starts = true, self.starts + 1 return self end
  function a:stop() self.on = false return self end
  function a:dispose() self.on = false end
  function a:resume() if not self.on then self:start() end return self end
  function a:resumeIf(c)
    if c == false then return self:stop() end
    return self:resume()
  end
  function a:isValid() return true end
  function a:isPlaying() return self.on end
  function a:isPaused() return false end
  function a:isWithinRange() return true end
  function a:getTimelinePosition() return -1 end
  function a:getDuration() return -1 end
  local l = HOST.sounds
  if type(ev) == 'string' and #l < 64 then
    a.event = ev
    l[#l + 1] = a
  end
  return setmetatable(a, INERT)
end
ac.AudioEvent = setmetatable({ fromFile = function() return sound() end, group = function() return sound() end, keepAlive = function() end },
  { __call = function(_, ev) return sound(ev) end })

-- (asked for afresh every frame: the same button again)
local button, buttons = ac.ControlButton, {}
function ac.ControlButton(id)
  buttons[id] = buttons[id] or button(id)
  return buttons[id]
end
ac.debug = function() end
ac.boostFrameRate = function() end

-- a frame ---------------------------------------------------------------------
-- s: the car (HOST.live); x: the physics script's 24 controller inputs, then
-- headlights, afterburner and jump jacks (the EXTRA_SWITCHES B and A)
function HOST.frame(s, x)
  n = 0
  for i = 0, 23 do cphys.scriptControllerInputs[i] = x[i + 1] end
  car.headlightsActive, car.extraB, car.extraA = x[25] > 0, x[26] > 0, x[27] > 0
  HOST.live(s)
  for i, m in ipairs(HOST.meshes) do put(3, i - 1, m.value[1], m.value[2], m.value[3]) end
  for i, a in ipairs(HOST.sounds) do
    put(4, i - 1, a.starts, a.on and 1 or 0, a.volume, a.cameraInteriorMultiplier, a.cameraExteriorMultiplier, a.pos.x, a.pos.y, a.pos.z,
      a.dir.x, a.dir.y, a.dir.z, a.up.x, a.up.y, a.up.z)
    for k, v in pairs(a.p) do put(5, i - 1, k - 1, v) end
  end
  return out, n
end
