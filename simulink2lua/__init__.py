"""simulink2lua -- compile Simulink subsystems (.mdl / .slx) into Lua functions.

Public API
----------
>>> from simulink2lua import compile_model
>>> lua_source = compile_model("controller.mdl", subsystem="Controller", dt=0.01)
"""
from .codegen import DEFAULT_DT, VERSION, LuaGenerator, compile_model, load_runtime
from .errors import (
    AlgebraicLoopError, ModelError, ParamError, ParseError, SimulinkLuaError,
    UnsupportedBlockError,
)
from .netlist import FlatNetlist, flatten
from .model import load_model, find_scope_system

__version__ = VERSION

__all__ = [
    "compile_model", "LuaGenerator", "load_runtime", "load_model", "find_scope_system",
    "flatten", "FlatNetlist", "DEFAULT_DT", "VERSION", "__version__",
    "SimulinkLuaError", "ParseError", "ModelError", "ParamError",
    "UnsupportedBlockError", "AlgebraicLoopError",
]
