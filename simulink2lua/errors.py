from __future__ import annotations

"""Exception hierarchy for simulink2lua."""


class SimulinkLuaError(Exception):
    """Base class for every error raised by this package."""


class ParseError(SimulinkLuaError):
    """The .mdl / .slx file could not be parsed."""

    def __init__(self, message: str, line: int | None = None):
        if line is not None:
            message = f"line {line}: {message}"
        super().__init__(message)


class ModelError(SimulinkLuaError):
    """The model structure is invalid or cannot be flattened."""


class ParamError(SimulinkLuaError):
    """A block parameter is missing or has an invalid value."""


class UnsupportedBlockError(SimulinkLuaError):
    """The model contains blocks this compiler cannot translate."""

    def __init__(self, entries):
        # entries: list of (path, block_type, reason)
        self.entries = list(entries)
        lines = ["model contains blocks that cannot be compiled to Lua:"]
        for path, btype, reason in self.entries:
            lines.append(f"  - {path} ({btype}): {reason}")
        super().__init__("\n".join(lines))


class AlgebraicLoopError(SimulinkLuaError):
    """A cycle of direct-feedthrough blocks was found."""

    def __init__(self, chain):
        self.chain = chain
        text = " -> ".join(chain)
        super().__init__(
            "algebraic loop detected: " + text +
            "\n  (direct-feedthrough blocks form a cycle; insert a Unit Delay / Delay "
            "or break the feedback path)"
        )
