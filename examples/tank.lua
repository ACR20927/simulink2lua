--[[
  simulink2lua v1.0.0 -- generated Lua model (do not edit by hand)
  source       : tank.mdl
  scope        : <root model>
  blocks       : 9   stateful blocks: 2
  inputs       : 2   outputs: 2
  default dt   : 0.01 s  (forward Euler for continuous blocks)

  Usage (functional - no new / reset / dt to set):
    local f = require('this_file')        -- the module itself is callable
    for k = 0, 300 do
      local t = k * 0.01                 -- you drive time in Lua
      local y = f({ u1, u2 }, t)         -- dt comes from successive t
    end
    -- state lives inside f and advances on each call;
    -- call f.reset() to start over with the initial states.
  Usage (object API - still available):
    local M = require('this_file')
    local mdl = M.new({ dt = 0.01 })      -- dt / t0 are optional
    local y = mdl:step({ u1, u2 })        -- one sample; t advances by dt
    local y2 = mdl:step({ u1 }, 0.5)      -- or pass t explicitly
    mdl:reset()                           -- initial states, t = t0
  Signals are Lua arrays of numbers (a scalar is a 1-element array).
  Continuous blocks (Integrator, Transfer Fcn, State-Space, Derivative,
  PID) use forward Euler with step dt; discrete blocks use exact
  recursions.  The model is compiled for a single sample rate.
]]

--[[ simulink2lua runtime -----------------------------------------------------
  Inlined at the top of every generated model file.

  Signal convention
    * every signal is a Lua array of doubles, 1-based  ( {1.0, 2.0, ...} )
    * a scalar signal is a one-element array              ( { 3.0 } )
    * helpers broadcast a 1-element array against longer arrays
    * helpers never mutate their arguments

  Compatible with Lua 5.1 .. 5.4, LuaJIT and the Lua embedded in lupa.
--]]
local rt = {}

rt.ZERO = { 0.0 }

local floor = math.floor
local ceil = math.ceil
local sqrt = math.sqrt
local log = math.log
local unpack = table.unpack or unpack

local LOG10 = math.log10 or function(x) return log(x, 10) end
local LOG2 = math.log2 or function(x) return log(x, 2) end
local ASINH = math.asinh or function(x) return log(x + sqrt(x * x + 1)) end
local ACOSH = math.acosh or function(x) return log(x + sqrt(x * x - 1)) end
local ATANH = math.atanh or function(x) return 0.5 * log((1 + x) / (1 - x)) end
local ATAN2 = function(y, x) return math.atan(y, x) end

-- ---------------------------------------------------------------------------
-- shape helpers
-- ---------------------------------------------------------------------------
function rt.sig(x)
  if type(x) == "table" then return x end
  if type(x) == "number" then return { x } end
  if type(x) == "boolean" then return { x and 1.0 or 0.0 } end
  if x == nil then return { 0.0 } end
  error("signal must be a number or an array, got " .. type(x))
end

function rt.copy(a)
  a = rt.sig(a)
  local r = {}
  for i = 1, #a do r[i] = a[i] end
  return r
end

function rt.fill(n, v)
  local r = {}
  for i = 1, n do r[i] = v end
  return r
end

function rt.zeros(n)
  return rt.fill(n, 0.0)
end

-- ---------------------------------------------------------------------------
-- element-wise arithmetic
-- ---------------------------------------------------------------------------
function rt.binop(f)
  return function(a, b)
    a = rt.sig(a); b = rt.sig(b)
    local na, nb = #a, #b
    if na == 1 and nb == 1 then return { f(a[1], b[1]) } end
    local n = na >= nb and na or nb
    local r = {}
    for i = 1, n do
      local x = (na == 1) and a[1] or a[i]
      local y = (nb == 1) and b[1] or b[i]
      if x == nil or y == nil then
        error(string.format("simulink2lua: vector size mismatch (%d vs %d elements)", na, nb))
      end
      r[i] = f(x, y)
    end
    return r
  end
end

rt.add = rt.binop(function(x, y) return x + y end)
rt.sub = rt.binop(function(x, y) return x - y end)
rt.mul = rt.binop(function(x, y) return x * y end)
rt.div = rt.binop(function(x, y) return x / y end)
rt.pow = rt.binop(function(x, y) return x ^ y end)
rt.min = rt.binop(function(x, y) if x <= y then return x else return y end end)
rt.max = rt.binop(function(x, y) if x >= y then return x else return y end end)
rt.rem = rt.binop(function(x, y) return math.fmod(x, y) end)
rt.mod = rt.binop(function(x, y) return x - floor(x / y) * y end)
rt.atan2 = rt.binop(ATAN2)
rt.hypot = rt.binop(function(x, y)
  if math.hypot then return math.hypot(x, y) end
  return sqrt(x * x + y * y)
end)

function rt.elem(f, a)
  a = rt.sig(a)
  local r = {}
  for i = 1, #a do r[i] = f(a[i]) end
  return r
end

local function neg1(x) return -x end
local function abs1(x) return x < 0 and -x or x end
local function sign1(x)
  if x > 0 then return 1.0 elseif x < 0 then return -1.0 else return 0.0 end
end
local function round1(x)
  if x >= 0 then return floor(x + 0.5) else return -floor(-x + 0.5) end
end
local function fix1(x)
  if x >= 0 then return floor(x) else return ceil(x) end
end
local function sqr1(x) return x * x end
local function recip1(x) return 1.0 / x end
local function pow10_1(x) return 10.0 ^ x end
local function log1(x) return log(x) end
local function log10_1(x) return LOG10(x) end
local function log2_1(x) return LOG2(x) end
local function sign_1(x) return sign1(x) end

rt.neg = function(a) return rt.elem(neg1, a) end
rt.abs = function(a) return rt.elem(abs1, a) end
rt.sign = function(a) return rt.elem(sign_1, a) end
rt.sqrt = function(a) return rt.elem(sqrt, a) end
rt.exp = function(a) return rt.elem(math.exp, a) end
rt.log = function(a) return rt.elem(log1, a) end
rt.log10 = function(a) return rt.elem(log10_1, a) end
rt.log2 = function(a) return rt.elem(log2_1, a) end
rt.sin = function(a) return rt.elem(math.sin, a) end
rt.cos = function(a) return rt.elem(math.cos, a) end
rt.tan = function(a) return rt.elem(math.tan, a) end
rt.asin = function(a) return rt.elem(math.asin, a) end
rt.acos = function(a) return rt.elem(math.acos, a) end
rt.atan = function(a) return rt.elem(math.atan, a) end
rt.sinh = function(a) return rt.elem(math.sinh, a) end
rt.cosh = function(a) return rt.elem(math.cosh, a) end
rt.tanh = function(a) return rt.elem(math.tanh, a) end
rt.asinh = function(a) return rt.elem(ASINH, a) end
rt.acosh = function(a) return rt.elem(ACOSH, a) end
rt.atanh = function(a) return rt.elem(ATANH, a) end
rt.floor = function(a) return rt.elem(floor, a) end
rt.ceil = function(a) return rt.elem(ceil, a) end
rt.round = function(a) return rt.elem(round1, a) end
rt.fix = function(a) return rt.elem(fix1, a) end
rt.square = function(a) return rt.elem(sqr1, a) end
rt.reciprocal = function(a) return rt.elem(recip1, a) end
rt.pow10 = function(a) return rt.elem(pow10_1, a) end

-- ---------------------------------------------------------------------------
-- saturation / dead zone / switch
-- ---------------------------------------------------------------------------
function rt.sat(x, lo, hi)
  x = rt.sig(x); lo = rt.sig(lo); hi = rt.sig(hi)
  local nx, nl, nh = #x, #lo, #hi
  local n = math.max(nx, nl, nh)
  local r = {}
  for i = 1, n do
    local xi = (nx == 1) and x[1] or x[i]
    local li = (nl == 1) and lo[1] or lo[i]
    local hi1 = (nh == 1) and hi[1] or hi[i]
    if xi == nil or li == nil or hi1 == nil then
      error("simulink2lua: saturation vector size mismatch")
    end
    if xi < li then xi = li elseif xi > hi1 then xi = hi1 end
    r[i] = xi
  end
  return r
end

function rt.deadzone(x, startz, endz)
  x = rt.sig(x); startz = rt.sig(startz); endz = rt.sig(endz)
  local nx, ns, ne = #x, #startz, #endz
  local n = math.max(nx, ns, ne)
  local r = {}
  for i = 1, n do
    local xi = (nx == 1) and x[1] or x[i]
    local lo = (ns == 1) and startz[1] or startz[i]
    local hi1 = (ne == 1) and endz[1] or endz[i]
    if xi == nil or lo == nil or hi1 == nil then
      error("simulink2lua: dead zone vector size mismatch")
    end
    if xi < lo then r[i] = xi - lo
    elseif xi > hi1 then r[i] = xi - hi1
    else r[i] = 0.0 end
  end
  return r
end

-- element-wise select: c ~= 0 chooses a, otherwise b (all args broadcast)
function rt.sel(c, a, b)
  c = rt.sig(c); a = rt.sig(a); b = rt.sig(b)
  local nc, na, nb = #c, #a, #b
  local n = math.max(nc, na, nb)
  local r = {}
  for i = 1, n do
    local ci = (nc == 1) and c[1] or c[i]
    local src = (ci ~= nil and ci ~= 0) and a or b
    local v
    if #src == 1 then v = src[1] else v = src[i] end
    if v == nil then
      error("simulink2lua: switch branch vector size mismatch")
    end
    r[i] = v
  end
  return r
end

-- ---------------------------------------------------------------------------
-- matrix / vector helpers
-- ---------------------------------------------------------------------------
function rt.matvec(K, u)
  u = rt.sig(u)
  local r = {}
  for i = 1, #K do
    local row = K[i]
    if #row ~= #u then
      error(string.format(
        "simulink2lua: matrix gain size mismatch: row %d has %d columns but the signal has %d elements",
        i, #row, #u))
    end
    local s = 0.0
    for j = 1, #row do s = s + row[j] * u[j] end
    r[i] = s
  end
  return r
end

function rt.mux(...)
  local r = {}
  local n = select("#", ...)
  for k = 1, n do
    local a = rt.sig(select(k, ...))
    for j = 1, #a do r[#r + 1] = a[j] end
  end
  return r
end

function rt.split(u, widths)
  u = rt.sig(u)
  if #u == 1 then u = rt.fill(#widths, u[1]) end  -- broadcast scalar to all ports
  local res = {}
  local pos = 1
  local total = 0
  for k = 1, #widths do
    local w = widths[k]
    if w < 0 then error("simulink2lua: demux width must be >= 0") end
    total = total + w
    local t = {}
    for j = 1, w do
      local v = u[pos + j - 1]
      if v == nil then
        error(string.format("simulink2lua: demux needs %d elements but the signal has %d", total, #u))
      end
      t[j] = v
    end
    res[k] = t
    pos = pos + w
  end
  if #u ~= total then
    error(string.format("simulink2lua: demux widths sum to %d but the signal has %d elements", total, #u))
  end
  return unpack(res, 1, #widths)
end

function rt.demux(u, n)
  u = rt.sig(u)
  local len = #u
  -- An unconnected Demux input is compiled as the scalar rt.ZERO.  Like all
  -- other rt helpers, broadcast a 1-element signal to every output port
  -- instead of failing the even-split check.
  if len == 1 and n > 1 then u = rt.fill(n, u[1]); len = n end
  local w = floor(len / n)
  if w * n ~= len then
    error(string.format("simulink2lua: %d signal elements cannot be split evenly into %d ports", len, n))
  end
  local widths = {}
  for k = 1, n do widths[k] = w end
  return rt.split(u, widths)
end

function rt.select(u, idx, one_based)
  u = rt.sig(u)
  local r = {}
  for k = 1, #idx do
    local i = one_based and idx[k] or (idx[k] + 1)
    local v = u[i]
    if v == nil then
      error(string.format("simulink2lua: selector index %d out of range (signal width %d)", idx[k], #u))
    end
    r[k] = v
  end
  return r
end

function rt.sumv(a)
  a = rt.sig(a)
  local s = 0.0
  for i = 1, #a do s = s + a[i] end
  return { s }
end

-- ---------------------------------------------------------------------------
-- relational / logical operators (outputs are 0.0 / 1.0)
-- ---------------------------------------------------------------------------
local REL = {
  ["=="] = function(x, y) if x == y then return 1.0 else return 0.0 end end,
  ["~="] = function(x, y) if x ~= y then return 1.0 else return 0.0 end end,
  ["<"]  = function(x, y) if x < y then return 1.0 else return 0.0 end end,
  ["<="] = function(x, y) if x <= y then return 1.0 else return 0.0 end end,
  [">"]  = function(x, y) if x > y then return 1.0 else return 0.0 end end,
  [">="] = function(x, y) if x >= y then return 1.0 else return 0.0 end end,
}

function rt.rel(op, a, b)
  local f = REL[op]
  if not f then error("simulink2lua: unknown relational operator '" .. tostring(op) .. "'") end
  return rt.binop(f)(a, b)
end

local LOP = {
  ["and"]  = function(x, y) if x ~= 0 and y ~= 0 then return 1.0 else return 0.0 end end,
  ["or"]   = function(x, y) if x ~= 0 or y ~= 0 then return 1.0 else return 0.0 end end,
  ["xor"]  = function(x, y) if (x ~= 0) ~= (y ~= 0) then return 1.0 else return 0.0 end end,
  ["nand"] = function(x, y) if x ~= 0 and y ~= 0 then return 0.0 else return 1.0 end end,
  ["nor"]  = function(x, y) if x ~= 0 or y ~= 0 then return 0.0 else return 1.0 end end,
  ["not"]  = function(x) if x ~= 0 then return 0.0 else return 1.0 end end,
}

function rt.logic(op, a, b)
  local f = LOP[op]
  if not f then error("simulink2lua: unknown logical operator '" .. tostring(op) .. "'") end
  if op == "not" then return rt.elem(f, a) end
  return rt.binop(f)(a, b)
end

-- ---------------------------------------------------------------------------
-- combinatorial logic truth table
-- ---------------------------------------------------------------------------
function rt.comb(tbl, ...)
  local n = select("#", ...)
  local idx = 1
  for k = 1, n do
    local a = rt.sig(select(k, ...))
    idx = idx * 2 + ((a[1] ~= 0) and 1 or 0)
  end
  local row = tbl[idx]
  if row == nil then
    error(string.format("simulink2lua: combinatorial logic truth table has no row %d", idx))
  end
  return rt.copy(row)
end

-- ---------------------------------------------------------------------------
-- lookup table (1-D)
--   mode:   "linear" | "nearest" | "below" | "above"
--   extrap: "clip" | "linear"
-- ---------------------------------------------------------------------------
function rt.lookup(vals, bp, u, mode, extrap)
  u = rt.sig(u)
  local n = #bp
  if #vals ~= n then
    error(string.format("simulink2lua: lookup table has %d values but %d breakpoints", #vals, n))
  end
  if n == 0 then error("simulink2lua: empty lookup table") end
  local r = {}
  for k = 1, #u do
    local x = u[k]
    local y
    if n == 1 then
      y = vals[1]
    elseif mode == "nearest" then
      local best, bd = 1, math.huge
      for i = 1, n do
        local d = abs1(x - bp[i])
        if d < bd then bd = d; best = i end
      end
      y = vals[best]
    elseif mode == "below" then
      y = vals[1]
      for i = 1, n do if bp[i] <= x then y = vals[i] end end
    elseif mode == "above" then
      y = vals[n]
      for i = n, 1, -1 do if bp[i] >= x then y = vals[i] end end
    else
      if x <= bp[1] then
        if extrap == "linear" and n > 1 then
          local s = (vals[2] - vals[1]) / (bp[2] - bp[1])
          y = vals[1] + s * (x - bp[1])
        else
          y = vals[1]
        end
      elseif x >= bp[n] then
        if extrap == "linear" and n > 1 then
          local s = (vals[n] - vals[n - 1]) / (bp[n] - bp[n - 1])
          y = vals[n] + s * (x - bp[n])
        else
          y = vals[n]
        end
      else
        local i = 1
        while i < n - 1 and bp[i + 1] < x do i = i + 1 end
        local t = (x - bp[i]) / (bp[i + 1] - bp[i])
        y = vals[i] + t * (vals[i + 1] - vals[i])
      end
    end
    r[k] = y
  end
  return r
end

-- ---------------------------------------------------------------------------
-- sources helpers
-- ---------------------------------------------------------------------------
function rt.dclock(t, ts)
  if ts == nil or ts <= 0 then ts = 1.0 end
  return { floor(t / ts + 1e-9) * ts }
end

function rt.pulse(t, phase, period, width_pct, amp, zero)
  -- high while (t - phase) mod period < width_pct% of period
  local ph = (t - phase) % period
  if ph < 0 then ph = ph + period end
  local on = ph < (width_pct / 100.0) * period - 1e-9 * period  -- tolerant of float round-off
  return rt.sel(on and 1.0 or 0.0, amp, zero)
end

function rt.pulse_sample(t, ts, period, width_pct, phase, amp, zero)
  if ts == nil or ts <= 0 then ts = 1.0 end
  local k = floor(t / ts + 1e-9)
  local ph = (k - phase) % period
  if ph < 0 then ph = ph + period end
  local on = ph < (width_pct / 100.0) * period - 1e-9 * period  -- tolerant of float round-off
  return rt.sel(on and 1.0 or 0.0, amp, zero)
end

function rt.sine_sample(t, ts, samples, phase, amp, bias)
  if ts == nil or ts <= 0 then ts = 0.01 end
  if samples == nil or samples == 0 then samples = 1 end
  local k = floor(t / ts + 1e-9)
  local ang = 2.0 * math.pi * (k + (phase or 0)) / samples
  return rt.add(rt.mul(amp, rt.sin({ ang })), bias)
end

-- selector whose indices arrive through an input port
function rt.select_dyn(u, idx, one_based)
  u = rt.sig(u); idx = rt.sig(idx)
  local r = {}
  for k = 1, #idx do
    local n = idx[k]
    if n >= 0 then n = floor(n + 0.5) else n = -floor(-n + 0.5) end
    local i = one_based and n or (n + 1)
    local val = u[i]
    if val == nil then
      error(string.format("simulink2lua: selector index %d out of range (signal width %d)", n, #u))
    end
    r[k] = val
  end
  return r
end

-- ---------------------------------------------------------------------------
-- pseudo random numbers (Lehmer generator + Box-Muller)
-- ---------------------------------------------------------------------------
local RNG = {}
RNG.__index = RNG

function RNG:_next()
  self.s = (self.s * 16807) % 2147483647
  return self.s / 2147483647
end

function RNG:_gauss1()
  local u1 = self:_next()
  if u1 < 1e-12 then u1 = 1e-12 end
  local u2 = self:_next()
  return sqrt(-2.0 * log(u1)) * math.cos(2.0 * math.pi * u2)
end

function RNG:gauss(mean, variance)
  mean = rt.sig(mean); variance = rt.sig(variance)
  local n = #mean
  if #variance > n then n = #variance end
  local r = {}
  for i = 1, n do
    local m = (#mean == 1) and mean[1] or mean[i]
    local v = (#variance == 1) and variance[1] or variance[i]
    r[i] = m + sqrt(v) * self:_gauss1()
  end
  return r
end

function rt.rng(seed)
  local s = floor(math.abs(seed or 0)) % 2147483647
  if s == 0 then s = 1 end
  return setmetatable({ s = s }, RNG)
end

local Model = {}
Model.__index = Model

local DEFAULT_DT = 0.01

local function init_state(s)
  -- [9] plant (TransferFcn)
  s[9] = { x1 = { 0.0 } }
  -- [5] Controller/i_prev (UnitDelay)
  s[5] = { v = { 0.0 } }
end

local M = {}

M.tool = "simulink2lua 1.0.0"
M.source = "tank.mdl"
M.scope = ""
M.n_inputs = 2
M.n_outputs = 2
M.n_blocks = 9
M.n_stateful = 2
M.default_dt = DEFAULT_DT

function M.new(params)
  params = params or {}
  local self = setmetatable({}, Model)
  self.dt = params.dt or DEFAULT_DT
  self.t0 = params.t0 or 0.0
  self:reset()
  return self
end

function Model:reset()
  self.t = self.t0
  self.state = {}
  init_state(self.state)
  return self
end

function Model:step(u, t)
  local s = self.state
  local dt = self.dt
  local v = {}
  t = t or self.t
  u = u or {}
  local in1 = rt.sig(u[1])
  local in2 = rt.sig(u[2])

  -- ---------------- output pass (topological order) ----------------
  -- [9] plant (TransferFcn)
  do
    local S = s[9]
    v[9] = { rt.mul({ 1.25 }, S.x1) }
  end
  -- [1] Controller/err (Sum)
  do
    v[1] = { rt.sub(in1, v[9][1]) }
  end
  -- [2] Controller/Kp (Gain)
  do
    v[2] = { rt.mul({ 2.0 }, v[1][1]) }
  end
  -- [3] Controller/Ki (Gain)
  do
    v[3] = { rt.mul({ 0.1 }, v[1][1]) }
  end
  -- [5] Controller/i_prev (UnitDelay)
  do
    local S = s[5]
    v[5] = { S.v }
  end
  -- [4] Controller/i_sum (Sum)
  do
    v[4] = { rt.add(v[5][1], v[3][1]) }
  end
  -- [6] Controller/sum_all (Sum)
  do
    v[6] = { rt.add(v[2][1], v[4][1]) }
  end
  -- [7] Controller/lim (Saturation)
  do
    v[7] = { rt.sat(v[6][1], { -10.0 }, { 10.0 }) }
  end
  -- [8] s_plant (Sum)
  do
    v[8] = { rt.sub(v[7][1], in2) }
  end

  -- ---------------- state update pass ----------------
  -- [9] plant (TransferFcn) update
  do
    local S = s[9]
    local nx1 = rt.add(S.x1, rt.mul({ dt }, rt.add(v[8][1], rt.mul({ -1.25 }, S.x1))))
    S.x1 = nx1
  end
  -- [5] Controller/i_prev (UnitDelay) update
  do
    local S = s[5]
    S.v = v[4][1]
  end

  self.t = t + dt
  return { v[9][1], v[7][1] }
end

-- ---------------- functional facade ----------------
local _fn_model = nil   -- hidden shared instance
local _fn_last_t = nil  -- previous t, for dt inference
local _fn_last_u = nil  -- previous u, to infer t when omitted

local function _fn_instance()
  if _fn_model == nil then _fn_model = M.new({}) end
  return _fn_model
end

function M.reset()
  local m = _fn_instance()
  m:reset()
  _fn_last_t = nil
  _fn_last_u = nil
  return M
end

setmetatable(M, {
  __call = function(_, u, t, g)
    local m = _fn_instance()
    if t == nil and u ~= nil then
      -- no explicit t: advance one model step like the object API
      t = m.t + m.dt
    end
    if t ~= nil and _fn_last_t ~= nil then
      local h = t - _fn_last_t
      if h > 0 then m.dt = h end
    end
    if t ~= nil then _fn_last_t = t end
    if u ~= nil then _fn_last_u = u end
    return m:step(u, t, g)
  end,
})

return M
