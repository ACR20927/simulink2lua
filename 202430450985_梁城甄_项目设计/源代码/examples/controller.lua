--[[
  simulink2lua mini -- 由 compiler.py 自动生成的 Lua 模块（请勿手改）
  作用域   : Controller
  模块数量 : 7（其中状态块 1）
  输入/输出: 2 / 1
  默认步长 : 0.01 秒（Integrator 使用前向欧拉）

  用法：
    local M = dofile("模块文件名.lua")
    local mdl = M.new({ dt = 0.01 })   -- dt / t0 可省略
    local y = mdl:step({ u1, u2 })      -- 采样一步，返回各输出端口
    local y = mdl:step({ u1 }, 1.25)    -- 也可显式指定当前时间 t
    mdl:reset()                         -- 状态与时间复位
]]
local M = {}

M.default_dt = 0.01
M.n_inputs = 2
M.n_outputs = 1
M.n_blocks = 7
M.n_stateful = 1

local function init_state()
  local s = {}
  s[5] = 0.0  -- [5] Controller/i_prev (UnitDelay)
  return s
end

function M.new(params)
  params = params or {}
  local self = setmetatable({}, { __index = M })
  self.dt = params.dt or M.default_dt
  self.t0 = params.t0 or 0.0
  self:reset()
  return self
end

function M:reset()
  self.t = self.t0
  self.s = init_state()
  return self
end

function M:step(u, t)
  u = u or {}
  t = t or self.t
  local dt = self.dt
  local s = self.s
  local u1 = u[1] or 0.0
  local u2 = u[2] or 0.0

  -- 输出阶段：按拓扑序计算每个模块的输出
  -- [1] Controller/err (Sum)
  local b1 = ((u1) - (u2))
  -- [2] Controller/Kp (Gain)
  local b2 = (2.0) * (b1)
  -- [3] Controller/Ki (Gain)
  local b3 = (0.1) * (b1)
  -- [5] Controller/i_prev (UnitDelay)
  local b5 = s[5]
  -- [4] Controller/i_sum (Sum)
  local b4 = ((b5) + (b3))
  -- [6] Controller/sum_all (Sum)
  local b6 = ((b2) + (b4))
  -- [7] Controller/lim (Saturation)
  local b7 = math.min(10.0, math.max(-10.0, b6))

  -- 状态更新阶段：状态块根据本步输入更新状态
  s[5] = b4  -- [5] Controller/i_prev (UnitDelay)

  self.t = t + dt
  return { b7 }
end

return M
