# simulink2lua

把 Simulink 模型（或其中一个子系统）编译成Lua函数的工具。  
半年前备考期末周的时候我就想干这个了。很不幸我的编译原理只考了七十多分，还是让ds大人来干这个活吧。  
这个也是我的期末课设。  

## 使用说明  
我有一个模型luatest，我要把模型里面的EV Algorithm 1子系统也就是控制算法模块变成一个lua函数，如图：
<img width="1040" height="806" alt="image" src="https://github.com/user-attachments/assets/e6bbeb5a-9b5a-4626-905b-6e25a1a1512b" />
生成了一个luatest.lua的文件。这个文件大致分为两部分，一部分用local储存模型中可能存在的状态量，比如积分模块在当前时刻的计数值等等；另一部分则是模型的执行逻辑，被封装成一个函数。这个函数的参数表包括所有原子系统的输入值和子系统中用到的所有的外部全局变量（因为单独把子系统拿出来后就无法以全局变量的形式读取到他们了，所以作为函数参数传递）以及时间计数t（单位s，用于计算步长）
一个调用的范例如下：
```
dofile("luatest.lua")   --会把luatest.lua加载到内存中。执行dofile会重新刷写内存中的所有值包括上面提到的状态量     

--定步长计时器
local t = 0
local dt=0.01 --10ms步长
while 1 do
    local deadline = os.clock() + dt       

    local torque = EV_Algorithm_1(t,参数1,参数2,...,参数n)

    t = t + 0.01
    while os.clock() < deadline do end          -- 等满 10ms 再跑下一拍
end


```
编译出来的lua脚本看起来不是很拟人，不要尝试去看懂它  

使用的时候大概率会有报错，比如报
```
失败:EV Algorithm 1/高转速转矩限制(放在功率限制之前)/Max Motor Trq vs. Spd Curve1(Lookup_n-D):
 parameter 'Table' = 'mot.trq': unexpected character '.' in'mot.trq'simulink
```
一般意味着你的Lookup_n-D查找表模块里面用了matlab工作空间里面的变量mot.trq，脚本显然是没法读到的，需要你把引用的变量替换成实际数值。  
又比如报错告诉你碰到了一个unknown symbol那就是碰上脚本不认识的模块了，需要让ai把这个模块的翻译规则写到blocks.py里面。你可以告诉我，或者自己解决它。  


## 项目结构

```
simulink2lua/             Python 包
  mdl_parser.py           经典 .mdl 文本格式的词法/语法解析
  slx_parser.py           .slx 与 OPC 文本包 .mdl 解析
  model.py                Block/Line/System IR、端口推断、加载入口
  netlist.py              展平、From/Goto 解析、子系统作用域
  matlab_expr.py          MATLAB 数值表达式/矩阵字面量求值
  blocks.py               模块语义库（每类模块一个翻译函数）
  runtime.lua             内联到生成文件中的 Lua 运行时
  codegen.py              拓扑排序、代数环检测、Lua 代码拼装
  cli.py / __main__.py    命令行入口（--gui 启动界面）
  gui.py                  Tk 图形界面
  gui_core.py             界面无关的请求逻辑（编译/检查/网表）
  errors.py               异常类型
simulink2lua_gui.py       桌面入口（PyInstaller 打包入口）
Simulink2Lua.spec         PyInstaller 打包配置
build.bat                 一键构建 exe + wheel + sdist
dist/                     构建产物（Simulink2Lua.exe、*.whl、*.tar.gz）
tests/
  test_unit.py            单元测试（不依赖 Simulink/MATLAB）
  test_reference.py       与 Simulink 参考轨迹的对比测试
  test_enabled.py         使能子系统语义测试
  test_while.py           While Iterator 子系统语义测试
  test_misc.py            新模块与数据存储/外部全局变量测试
  test_gui_core.py        图形界面请求层测试
  fixtures/fx_*           真实 Simulink 模型（.mdl/.slx）及参考数据
examples/
  tank.mdl                示例模型（PI 控制器子系统 + 一阶对象）
  tank.lua                整个模型编译结果
  tank_controller.lua     只编译 Controller 子系统的结果
  run_demo.py             编译 + 仿真演示
tools/
  make_fixtures.m         MATLAB 脚本：生成 fixture 模型与参考数据
  compare_fixtures.py     开发用逐列误差对比脚本
docs/
  gui.png                 图形界面截图
pyproject.toml
```
