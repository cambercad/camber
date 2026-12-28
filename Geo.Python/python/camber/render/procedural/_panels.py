"""Parameter schema for Camber's wood paneling recipes.

Kept free of Warp so recipe checks can run before a CUDA bake.
"""

from __future__ import annotations

from copy import deepcopy


PANEL_IDS = ("panel/spruce", "panel/pine", "panel/larch", "panel/white", "panel/brown")
_SPECIES = {
    "panel/spruce": "spruce", "panel/pine": "pine", "panel/larch": "larch",
    "panel/white": "spruce", "panel/brown": "spruce",
}
_TONES = ("natural", "white", "brown")
_DEFAULT_TONE = {"panel/white": "white", "panel/brown": "brown"}
_PROFILES = ("v_groove", "square", "flat")
_FINISHES = ("matte", "oiled", "lacquered")

_UNIT = {"type": "number", "minimum": 0.0, "maximum": 1.0}
PANEL_PARAMETERS = {
    "tone": {
        "type": "string", "enum": list(_TONES), "default": "natural",
        "description": "Color of ordinary timber. white is pale and whitish, brown is a warmer medium brown.",
    },
    "profile": {
        "type": "string", "enum": list(_PROFILES), "default": "v_groove",
        "description": "Joint between boards. v_groove is the usual room and ceiling Täfer.",
    },
    "finish": {
        "type": "string", "enum": list(_FINISHES), "default": "matte",
        "description": "Surface treatment of ordinary construction timber.",
    },
    "boards": {
        "type": "integer", "minimum": 2, "maximum": 32, "default": 8,
        "description": "Boards across one texture tile, perpendicular to the grain.",
    },
    "direction": {
        "type": "number", "enum": [0, 90], "default": 0,
        "description": "0 runs the grain along U. 90 runs the grain along V.",
    },
    "groove": {
        **_UNIT, "minimum": 0.01, "maximum": 0.20, "default": 0.055,
        "description": "Joint width as a fraction of one board.",
    },
    "end_joints": {
        "type": "boolean", "default": False,
        "description": "Add staggered butt joints along the boards.",
    },
}

_LABELS = {
    "panel/spruce": "Spruce Täfer paneling",
    "panel/pine": "Pine Täfer paneling",
    "panel/larch": "Larch Täfer paneling",
    "panel/white": "White whitish Täfer paneling",
    "panel/brown": "Brown brownish Täfer paneling",
}


def is_panel(name):
    return name in _SPECIES


def panel_summaries():
    return [{"id": name, "label": _LABELS[name], "family": "panel"} for name in PANEL_IDS]


def describe_panel(name):
    if not is_panel(name):
        raise KeyError(name)
    return {
        "id": name,
        "label": _LABELS[name],
        "family": "panel",
        "maps": ["color", "normal", "roughness", "displacement", "occlusion"],
        "parameters": {
            "type": "object",
            "properties": deepcopy(PANEL_PARAMETERS),
            "additionalProperties": False,
        },
    }


def resolve_panel(name, parameters=None):
    """Return bake settings for a panel recipe, or raise ValueError/KeyError."""
    if not is_panel(name):
        raise KeyError(f"Unknown material {name!r}. Use list_materials() to find installed IDs.")
    overrides = dict(parameters or {})
    unknown = overrides.keys() - PANEL_PARAMETERS.keys()
    if unknown:
        names = ", ".join(sorted(unknown))
        raise ValueError(f"Unsupported parameters for {name!r}: {names}. See describe_material().")

    tone = overrides.get("tone", _DEFAULT_TONE.get(name, "natural"))
    profile = overrides.get("profile", "v_groove")
    finish = overrides.get("finish", "matte")
    boards = overrides.get("boards", 8)
    direction = overrides.get("direction", 0)
    groove = overrides.get("groove", 0.055)
    end_joints = overrides.get("end_joints", False)

    if tone not in _TONES:
        raise ValueError(f"tone must be one of {', '.join(_TONES)}")
    if profile not in _PROFILES:
        raise ValueError(f"profile must be one of {', '.join(_PROFILES)}")
    if finish not in _FINISHES:
        raise ValueError(f"finish must be one of {', '.join(_FINISHES)}")
    if type(boards) is not int or not 2 <= boards <= 32:
        raise ValueError("boards must be an integer from 2 to 32")
    if direction not in (0, 90, 0.0, 90.0):
        raise ValueError("direction must be 0 or 90")
    if type(groove) is bool or not isinstance(groove, (int, float)) or not 0.01 <= float(groove) <= 0.20:
        raise ValueError("groove must be a number from 0.01 to 0.20")
    if type(end_joints) is not bool:
        raise ValueError("end_joints must be a boolean")

    return {
        "species": {"spruce": 0, "pine": 1, "larch": 2}[_SPECIES[name]],
        "tone": _TONES.index(tone),
        "profile": _PROFILES.index(profile),
        "finish": _FINISHES.index(finish),
        "boards": boards,
        "direction": 90 if float(direction) == 90 else 0,
        "groove": float(groove),
        "end_joints": 1 if end_joints else 0,
    }
