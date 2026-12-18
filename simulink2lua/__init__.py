"""simulink2lua -- compile Simulink subsystems (.mdl / .slx) into Lua functions.

Public API
----------
>>> from simulink2lua import compile_model
>>> lua_source = compile_model("controller.mdl", subsystem="Controller",
...                            func_name="Controller")
>>> # the generated Lua chunk defines: Controller(t, p1..pN, g1..gM)
"""
from .codegen import VERSION, LuaGenerator, compile_model, load_runtime
from .errors import (
    AlgebraicLoopError, ModelError, ParamError, ParseError, SimulinkLuaError,
    UnsupportedBlockError,
)
from .netlist import FlatNetlist, flatten
from .model import load_model, find_scope_system

__version__ = VERSION

__all__ = [
    "compile_model", "LuaGenerator", "load_runtime", "load_model", "find_scope_system",
    "flatten", "FlatNetlist", "VERSION", "__version__",
    "SimulinkLuaError", "ParseError", "ModelError", "ParamError",
    "UnsupportedBlockError", "AlgebraicLoopError",
]
