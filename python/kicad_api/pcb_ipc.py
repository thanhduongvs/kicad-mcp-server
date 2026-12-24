"""The IPC board engine: pcbnew's module-level names, answered over KiCad's IPC API.

``BOARD`` keeps a local copy of the items it has read and the edits made to them, and
sends the edits to KiCad in one commit. It is bound to one of two KiCads:

* the editor that has the board open (``live_board``), where a save goes through it;
* a headless KiCad 11 server (``LoadBoard``, ``BOARD()``), which works on a private
  copy of the file; ``SaveBoard`` writes that copy over the caller's file.
"""

from __future__ import annotations

import json
import logging
import os
import re
import shutil
import threading
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

from google.protobuf.empty_pb2 import Empty  # type: ignore[import-untyped]
from kicad_api import pcb_items as _items
from kicad_api.pcb_geometry import *  # noqa: F401,F403  (pcbnew's value types)
from kicad_api.pcb_geometry import (
    BOX2I,
    LSET,
    SHAPE_POLY_SET,
    VECTOR2I,
    B_Cu,
    Edge_Cuts,
    F_Cu,
    copper_order,
    is_copper,
    outline_polygons,
)
from kicad_api.pcb_items import *  # noqa: F401,F403
from kicad_api.pcb_items import (
    BOARD_ITEM,
    FOOTPRINT,
    LAYER_NAMES,
    NETINFO_ITEM,
    PCB_GROUP,
    PCB_SHAPE,
    PCB_TRACK,
    ZONE,
    fresh_ids,
    from_api,
    graphic_paths,
    put,
    to_api,
    unpack,
    vec,
)
from kicad_api.pcb_server import HeadlessServer, headless_cli, project_stamp
from kicad_api.ses_import import read_session
from kipy.proto.board import board_commands_pb2 as bc
from kipy.proto.board import board_types_pb2 as pb
from kipy.proto.common.commands import editor_commands_pb2 as ec
from kipy.proto.common.types import base_types_pb2 as base
from kipy.proto.common.types import enums_pb2 as enums
from kipy.proto.common.types import project_settings_pb2 as ps
from utils.subprocess_flags import windows_no_console_flags

logger = logging.getLogger("kicad_interface")

globals().update(LAYER_NAMES)  # F_Cu, In1_Cu, User_1 ... as pcbnew names them

LT_UNDEFINED, LT_SIGNAL, LT_POWER, LT_MIXED, LT_JUMPER = -1, 0, 1, 2, 3
_LAYER_TYPES = ("signal", "power", "mixed", "jumper")
LIVE_TIMEOUT_MS = 60_000
CHUNK = 400  # items per request; one huge message would pass the socket's size limit

_BLANK = (
    '(kicad_pcb (version 20241229) (generator "pcbnew") (general (thickness 1.6)) (paper "A4")\n'
    '\t(layers (0 "F.Cu" signal) (2 "B.Cu" signal) (9 "F.Adhes" user "F.Adhesive")'
    ' (11 "B.Adhes" user "B.Adhesive") (13 "F.Paste" user) (15 "B.Paste" user)'
    ' (5 "F.SilkS" user "F.Silkscreen") (7 "B.SilkS" user "B.Silkscreen") (1 "F.Mask" user)'
    ' (3 "B.Mask" user) (17 "Dwgs.User" user "User.Drawings") (19 "Cmts.User" user'
    ' "User.Comments") (21 "Eco1.User" user "User.Eco1") (23 "Eco2.User" user "User.Eco2")'
    ' (25 "Edge.Cuts" user) (27 "Margin" user) (31 "F.CrtYd" user "F.Courtyard")'
    ' (29 "B.CrtYd" user "B.Courtyard") (35 "F.Fab" user) (33 "B.Fab" user)'
    ' (39 "User.1" user) (41 "User.2" user) (43 "User.3" user) (45 "User.4" user))\n)\n'
)


class PcbError(RuntimeError):
    """KiCad refused a change."""


def standard_layer_name(layer: int) -> str:
    """KiCad's own shown name for a layer, such as ``F.Silkscreen``."""
    name = _STANDARD.get(layer)
    return name if name is not None else ""


def file_layer_name(layer: int) -> str:
    """The untranslated name, as in board files and on kicad-cli's command line."""
    return _FILE_NAMES[layer]


def _file_layer_names() -> Dict[int, str]:
    out = {}
    for name, layer in LAYER_NAMES.items():
        head, _, tail = name.partition("_")
        out[layer] = f"{head}.{tail}" if tail else head
    return out


_FILE_NAMES = _file_layer_names()
_STANDARD = {
    **_FILE_NAMES,
    LAYER_NAMES["F_SilkS"]: "F.Silkscreen",
    LAYER_NAMES["B_SilkS"]: "B.Silkscreen",
    LAYER_NAMES["F_Adhes"]: "F.Adhesive",
    LAYER_NAMES["B_Adhes"]: "B.Adhesive",
    LAYER_NAMES["F_CrtYd"]: "F.Courtyard",
    LAYER_NAMES["B_CrtYd"]: "B.Courtyard",
    LAYER_NAMES["Dwgs_User"]: "User.Drawings",
    LAYER_NAMES["Cmts_User"]: "User.Comments",
    LAYER_NAMES["Eco1_User"]: "User.Eco1",
    LAYER_NAMES["Eco2_User"]: "User.Eco2",
}


# --- net classes and design settings ---------------------------------------------------


class NETCLASS:
    """A net class; sizes in nanometres."""

    _FIELDS = {
        "Clearance": 200000,
        "TrackWidth": 200000,
        "ViaDiameter": 600000,
        "ViaDrill": 300000,
        "uViaDiameter": 300000,
        "uViaDrill": 100000,
        "DiffPairWidth": 200000,
        "DiffPairGap": 250000,
        "Priority": 0,
    }

    def __init__(self, name: str, proto: Any = None) -> None:
        self._name = str(name)
        self._v: Dict[str, int] = dict(self._FIELDS)
        if proto is None:
            return
        b = proto.board
        for key, field in (
            ("Clearance", "clearance"),
            ("TrackWidth", "track_width"),
            ("DiffPairWidth", "diff_pair_track_width"),
            ("DiffPairGap", "diff_pair_gap"),
        ):
            if b.HasField(field):
                self._v[key] = getattr(b, field).value_nm
        for key, field in (("Via", "via_stack"), ("uVia", "microvia_stack")):
            stack = getattr(b, field)
            if stack.copper_layers:
                self._v[key + "Diameter"] = stack.copper_layers[0].size.x_nm
            if stack.drill.diameter.x_nm:
                self._v[key + "Drill"] = stack.drill.diameter.x_nm
        self._v["Priority"] = proto.priority

    def GetName(self) -> str:
        return self._name

    GetHumanReadableName = GetVariableSubstitutionName = GetName

    def SetName(self, name: str) -> None:
        self._name = str(name)


def _class_accessors() -> None:
    for key in NETCLASS._FIELDS:

        def get(self: Any, _key: str = key) -> int:
            return self._v[_key]

        def set_(self: Any, value: Any, _key: str = key) -> None:
            self._v[_key] = int(value)

        prefix = "Getu" if key[0] == "u" else "Get"
        name = key[1:] if key[0] == "u" else key
        setattr(NETCLASS, prefix + name, get)
        setattr(NETCLASS, prefix.replace("Get", "Set") + name, set_)


_class_accessors()


class _Found(dict):
    """A dict that also answers ``has_key``, as pcbnew's maps do."""

    def has_key(self, key: Any) -> bool:
        return key in self


class NETINFO_LIST:
    def __init__(self, board: "BOARD") -> None:
        self._board = board

    def NetsByName(self) -> Dict[str, NETINFO_ITEM]:
        return _Found(self._board._nets())

    def NetsByNetcode(self) -> Dict[int, NETINFO_ITEM]:
        return _Found({n.GetNetCode(): n for n in self._board._nets().values()})

    def GetNetCount(self) -> int:
        return len(self._board._nets())

    def GetNetItem(self, key: Any) -> Optional[NETINFO_ITEM]:
        nets = self._board._nets()
        if isinstance(key, str):
            return nets.get(key)
        return next((n for n in nets.values() if n.GetNetCode() == key), None)

    def __iter__(self) -> Any:
        return iter(self._board._nets().values())


class NET_SETTINGS:
    """Net classes of the project as the board sees them. The project file is the record;
    ``create_netclass`` and the like write it themselves."""

    def __init__(self, board: "BOARD") -> None:
        self._board = board

    def GetDefaultNetclass(self) -> NETCLASS:
        return self._board._default()

    def GetNetclasses(self) -> Dict[str, NETCLASS]:
        return self._board._classes()

    def SetNetclass(self, name: str, netclass: NETCLASS) -> None:
        self._board._classes()[str(name)] = netclass

    def SetNetclassPatternAssignment(self, pattern: str, name: str) -> None:
        self._board._drop_net_classes()

    def ClearAllCaches(self, *_: Any) -> None:
        self._board._drop_net_classes()

    ClearNetclassPatternAssignments = ClearNetclassLabelAssignment = ClearAllCaches

    def GetEffectiveNetClass(self, name: str) -> NETCLASS:
        return self._board._class_of(name)


# pcbnew's attribute -> (key in the project file's rules, KiCad's default in mm)
_RULES = {
    "m_MinClearance": ("min_clearance", 0.0),
    "m_TrackMinWidth": ("min_track_width", 0.2),
    "m_ViasMinSize": ("min_via_diameter", 0.5),
    "m_ViasMinAnnularWidth": ("min_via_annular_width", 0.1),
    "m_MinThroughDrill": ("min_through_hole_diameter", 0.3),
    "m_MicroViasMinSize": ("min_microvia_diameter", 0.2),
    "m_MicroViasMinDrill": ("min_microvia_drill", 0.1),
    "m_CopperEdgeClearance": ("min_copper_edge_clearance", 0.5),
    "m_HoleClearance": ("min_hole_clearance", 0.25),
    "m_HoleToHoleMin": ("min_hole_to_hole", 0.25),
    "m_SilkClearance": ("min_silk_clearance", 0.0),
    "m_MinConn": ("min_connection", 0.0),
    "m_MinGrooveWidth": ("min_groove_width", 0.0),
}


class BOARD_DESIGN_SETTINGS:
    """Design rules. The API does not offer them, so they are read from the project file
    and written back to it when the board is saved."""

    def __init__(self, board: "BOARD") -> None:
        object.__setattr__(self, "_board", board)
        object.__setattr__(self, "_custom", {})
        object.__setattr__(self, "_edits", {})
        object.__setattr__(self, "_stamp", None)
        object.__setattr__(self, "_rules", {})

    def _read(self) -> Dict[str, Any]:
        path = self._board._project_file()
        stamp = project_stamp(path) if path else None
        if stamp != self._stamp or stamp is None:
            rules: Dict[str, Any] = {}
            try:
                data = json.loads(Path(path).read_text(encoding="utf-8")) if path else {}
                rules = data.get("board", {}).get("design_settings", {}).get("rules", {}) or {}
            except (OSError, ValueError, AttributeError) as exc:
                logger.debug(f"No design rules in {path}: {exc}")
            object.__setattr__(self, "_rules", rules)
            object.__setattr__(self, "_stamp", stamp)
        return {**self._rules, **self._edits}

    def __getattr__(self, name: str) -> Any:
        if name in _RULES:
            key, default = _RULES[name]
            value = self._read().get(key, default)
            return FromMM(value if isinstance(value, (int, float)) else default)  # noqa: F405
        raise AttributeError(name)

    def __setattr__(self, name: str, value: Any) -> None:
        if name not in _RULES:
            raise AttributeError(f"KiCad's design settings have no {name}")
        self._edits[_RULES[name][0]] = int(value) / 1_000_000

    @property
    def m_NetSettings(self) -> NET_SETTINGS:
        return NET_SETTINGS(self._board)

    def write(self, path: str) -> None:
        """Put the edited rules in the project file of the board at ``path``."""
        if not self._edits:
            return
        pro = Path(path).with_suffix(".kicad_pro")
        try:
            data = json.loads(pro.read_text(encoding="utf-8")) if pro.is_file() else {}
        except ValueError as exc:
            raise PcbError(f"{pro.name} is not valid JSON, design rules not saved: {exc}") from exc
        section = data.setdefault("board", {}).setdefault("design_settings", {})
        section.setdefault("rules", {}).update(self._edits)
        pro.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8", newline="\n")
        self._edits.clear()

    def GetCurrentTrackWidth(self) -> int:
        return self._current("track", "GetTrackWidth")

    def GetCurrentViaSize(self) -> int:
        return self._current("via", "GetViaDiameter")

    def GetCurrentViaDrill(self) -> int:
        return self._current("drill", "GetViaDrill")

    def _current(self, key: str, getter: str) -> int:
        own = self._custom.get(key)
        if own and self._custom.get("on"):
            return own
        return getattr(self._board._default(), getter)()

    def UseCustomTrackViaSize(self, on: Any = None) -> bool:
        if on is not None:
            self._custom["on"] = bool(on)
        return bool(self._custom.get("on"))

    def SetCustomTrackWidth(self, width: Any) -> None:
        self._custom["track"] = int(width)

    def SetCustomViaSize(self, width: Any) -> None:
        self._custom["via"] = int(width)

    def SetCustomViaDrill(self, width: Any) -> None:
        self._custom["drill"] = int(width)

    def GetAuxOrigin(self) -> VECTOR2I:
        return self._board._origin(bc.BOT_DRILL)

    def GetGridOrigin(self) -> VECTOR2I:
        return self._board._origin(bc.BOT_GRID)

    def SetAuxOrigin(self, p: Any) -> None:
        self._board._origin(bc.BOT_DRILL, p)

    def SetGridOrigin(self, p: Any) -> None:
        self._board._origin(bc.BOT_GRID, p)

    def GetBoardThickness(self) -> int:
        return self._board._thickness()

    def GetCopperLayerCount(self) -> int:
        return self._board.GetCopperLayerCount()

    def GetEnabledLayers(self) -> LSET:
        return self._board.GetEnabledLayers()


class TITLE_BLOCK:
    def __init__(self, board: "BOARD") -> None:
        self._board = board
        command = ec.GetTitleBlockInfo(document=board._doc)
        self._p = board._send(command, base.TitleBlockInfo)

    def _set(self, name: str, value: Any) -> None:
        setattr(self._p, name, str(value))
        command = ec.SetTitleBlockInfo(document=self._board._doc, title_block=self._p)
        self._board._send(command, Empty)

    def GetComment(self, i: int) -> str:
        return getattr(self._p, f"comment{i + 1}")

    def SetComment(self, i: int, text: Any) -> None:
        self._set(f"comment{i + 1}", text)

    GetTitle = lambda self: self._p.title  # noqa: E731
    GetDate = lambda self: self._p.date  # noqa: E731
    GetRevision = lambda self: self._p.revision  # noqa: E731
    GetCompany = lambda self: self._p.company  # noqa: E731

    def SetTitle(self, text: Any) -> None:
        self._set("title", text)

    def SetDate(self, text: Any) -> None:
        self._set("date", text)

    def SetRevision(self, text: Any) -> None:
        self._set("revision", text)

    def SetCompany(self, text: Any) -> None:
        self._set("company", text)


# --- the board -------------------------------------------------------------------------

_KINDS = {
    "footprints": (enums.KOT_PCB_FOOTPRINT,),
    "tracks": (enums.KOT_PCB_TRACE, enums.KOT_PCB_ARC, enums.KOT_PCB_VIA),
    "zones": (enums.KOT_PCB_ZONE,),
    "drawings": (
        enums.KOT_PCB_SHAPE,
        enums.KOT_PCB_TEXT,
        enums.KOT_PCB_TEXTBOX,
        enums.KOT_PCB_DIMENSION,
    ),
    "groups": (enums.KOT_PCB_GROUP,),
}


def _kind_of(item: Any) -> str:
    for kind, cls in (
        ("footprints", FOOTPRINT),
        ("tracks", PCB_TRACK),
        ("zones", ZONE),
        ("groups", PCB_GROUP),
    ):
        if isinstance(item, cls):
            return kind
    return "drawings"


class BOARD:
    """An open board."""

    def __init__(self, *_: Any, kicad: Any = None, server: Any = None, path: str = "") -> None:
        self._lock = threading.RLock()
        self._server: Optional[HeadlessServer] = server
        self._path, self._stamp = path, project_stamp(path) if path else None
        if kicad is None:
            self._server = _serve_text("board.kicad_pcb", _BLANK)
            kicad = self._server.kicad
        self._connect(kicad)
        self._items: Dict[str, List[Any]] = {}
        self._index: Dict[str, Any] = {}
        self._new: Dict[str, Any] = {}
        self._dirty: Dict[str, Any] = {}
        self._gone: Dict[str, Any] = {}
        self._net_items: Optional[Dict[str, NETINFO_ITEM]] = None
        self._extra_nets: Dict[str, NETINFO_ITEM] = {}
        self._class_cache: Optional[Dict[str, NETCLASS]] = None
        self._net_class: Dict[str, NETCLASS] = {}
        self._layers: Optional[LSET] = None
        self._layer_names: Dict[int, str] = {}
        self._layer_types: Dict[int, int] = {}
        self._thick = 0
        self._renamed: Dict[int, str] = {}
        self._retyped: Dict[int, int] = {}
        self._settings = BOARD_DESIGN_SETTINGS(self)
        self._title: Optional[TITLE_BLOCK] = None

    # --- talking to KiCad
    def _connect(self, kicad: Any) -> None:
        self._kicad = kicad
        self._major = int(kicad.get_version().major)
        self._client = kicad._client
        documents = ec.GetOpenDocuments(type=base.DOCTYPE_PCB)
        found = self._client.send(documents, ec.GetOpenDocumentsResponse).documents
        if not found:
            raise PcbError("no board is open in KiCad")
        self._doc = found[0]

    @property
    def live(self) -> bool:
        """True when the board is the one open in the KiCad editor."""
        return self._server is None

    def _send(self, command: Any, reply: Any) -> Any:
        with self._lock:
            return self._client.send(command, reply)

    def _request(self, cls: Any) -> Any:
        command = cls()
        if "header" not in cls.DESCRIPTOR.fields_by_name:  # commits, in older kicad-python
            return command
        command.header.document.CopyFrom(self._doc)
        return command

    def GetBoard(self) -> "BOARD":
        return self

    def GetClass(self) -> str:
        return "BOARD"

    # --- items
    def _load(self, kind: str) -> List[Any]:
        if kind not in self._items:
            with self._lock:
                self.flush()
                command = self._request(ec.GetItems)
                command.types.extend(_KINDS[kind])
                reply = self._client.send(command, ec.GetItemsResponse)
                items = [unpack(x, self) for x in reply.items]
                self._items[kind] = items
                self._index.update((x._p.id.value, x) for x in items)
        return self._items[kind]

    def _all_items(self) -> Iterable[Any]:
        for kind in _KINDS:
            yield from self._load(kind)

    def GetFootprints(self) -> List[FOOTPRINT]:
        return list(self._load("footprints"))

    Footprints = GetFootprints

    def GetTracks(self) -> List[PCB_TRACK]:
        return list(self._load("tracks"))

    Tracks = GetTracks

    def Zones(self) -> List[ZONE]:
        return list(self._load("zones"))

    def GetArea(self, i: int) -> ZONE:
        return self._load("zones")[i]

    def GetAreaCount(self) -> int:
        return len(self._load("zones"))

    def GetDrawings(self) -> List[Any]:
        return list(self._load("drawings"))

    Drawings = GetDrawings

    def Groups(self) -> List[PCB_GROUP]:
        return list(self._load("groups"))

    def GetPads(self) -> List[Any]:
        return [p for f in self._load("footprints") for p in f.Pads()]

    def FindFootprintByReference(self, reference: str) -> Optional[FOOTPRINT]:
        return next(
            (f for f in self._load("footprints") if f.GetReference() == str(reference)), None
        )

    def _group_of(self, uuid: str) -> Optional[PCB_GROUP]:
        return next((g for g in self._load("groups") if uuid in g._ids()), None)

    def _changed(self, item: Any) -> None:
        uuid = item._p.id.value
        if uuid not in self._new:
            self._dirty[uuid] = item

    def Add(self, item: Any, *_: Any) -> None:
        if isinstance(item, NETINFO_ITEM):
            self._nets()
            if item.GetNetname() not in self._net_items:  # type: ignore[operator]
                item._board = self
                item._code = len(self._net_items)  # type: ignore[arg-type]
                self._extra_nets[item.GetNetname()] = item
                self._net_items[item.GetNetname()] = item  # type: ignore[index]
            return
        self._load(_kind_of(item)).append(item)
        item._owner, uuid = self, item._p.id.value
        self._index[uuid] = item
        if uuid in self._gone and item is self._gone[uuid]:
            del self._gone[uuid]  # taken off and put back: KiCad still has it
            self._dirty[uuid] = item
        else:
            self._new[uuid] = item

    def Delete(self, item: Any) -> None:
        owner = item._owner
        if isinstance(owner, FOOTPRINT):
            owner.Delete(item)
            return
        uuid = item._p.id.value
        items = self._load(_kind_of(item))
        items[:] = [x for x in items if x is not item]
        self._index.pop(uuid, None)
        self._dirty.pop(uuid, None)
        if self._new.pop(uuid, None) is None:
            self._gone[uuid] = item
        item._owner = None

    Remove = DeleteNative = RemoveNative = Delete

    def flush(self, message: str = "") -> None:
        """Send the edits to KiCad. In the editor they become one undo step."""
        with self._lock:
            if not (self._new or self._dirty or self._gone):
                return
            new, dirty, gone = self._new, self._dirty, self._gone
            self._new, self._dirty, self._gone = {}, {}, {}
            commit = None
            if self.live:
                commit = self._send(self._request(ec.BeginCommit), ec.BeginCommitResponse).id
            try:
                self._delete(list(gone))
                self._write(ec.CreateItems, ec.CreateItemsResponse, "created_items", new)
                self._write(ec.UpdateItems, ec.UpdateItemsResponse, "updated_items", dirty)
            except Exception:
                if commit is not None:
                    self._end(commit, ec.CMA_DROP)
                # What KiCad now holds is uncertain, so read everything again when asked.
                self._forget()
                raise
            if commit is not None:
                self._end(commit, ec.CMA_COMMIT, message or "MCP edit")

    def _end(self, commit: Any, action: int, message: str = "") -> None:
        command = self._request(ec.EndCommit)
        command.id.CopyFrom(commit)
        command.action, command.message = action, message
        self._send(command, ec.EndCommitResponse)

    def _delete(self, uuids: List[str]) -> None:
        for i in range(0, len(uuids), CHUNK):
            command = self._request(ec.DeleteItems)
            for uuid in uuids[i : i + CHUNK]:
                command.item_ids.add().value = uuid
            reply = self._send(command, ec.DeleteItemsResponse)
            for one in reply.deleted_items:
                if one.status == ec.IDS_IMMUTABLE:
                    raise PcbError(f"KiCad did not delete {one.id.value}")

    def _write(self, cls: Any, reply_cls: Any, results: str, items: Dict[str, Any]) -> None:
        # Groups last: they name items that have to be on the board first.
        ordered = sorted(items.values(), key=lambda x: isinstance(x, PCB_GROUP))
        size = 40 if any(isinstance(x, FOOTPRINT) for x in ordered) else CHUNK
        for i in range(0, len(ordered), size):
            part = ordered[i : i + size]
            command = self._request(cls)
            for item in part:
                message = item._packed() if isinstance(item, FOOTPRINT) else item._p
                command.items.add().Pack(message)
            reply = self._send(command, reply_cls)
            for item, one in zip(part, getattr(reply, results)):
                if one.status.code != ec.ISC_OK:
                    why = one.status.error_message or ec.ItemStatusCode.Name(one.status.code)
                    raise PcbError(f"KiCad refused {item!r}: {why}")

    def changed_footprints(self) -> List[str]:
        """References of footprints already in KiCad that the next flush rewrites."""
        return [x.GetReference() for x in self._dirty.values() if isinstance(x, FOOTPRINT)]

    def discard(self) -> None:
        """Drop the edits that were not sent."""
        if self._new or self._dirty or self._gone:
            self._forget()

    def _forget(self) -> None:
        self._items.clear()
        self._index.clear()
        self._new, self._dirty, self._gone = {}, {}, {}
        self._net_items = None

    def refresh(self) -> None:
        """Read the board again (the user may have edited it in the editor)."""
        self._forget()
        self._drop_net_classes()
        self._layers, self._title = None, None
        self._layer_names.clear()
        self._layer_types.clear()

    def _flip(self, item: Any, top_bottom: bool) -> None:
        self.flush()
        command = self._request(bc.FlipItems)
        command.items.add().value = item._p.id.value
        command.direction = bc.BFD_TOP_BOTTOM if top_bottom else bc.BFD_LEFT_RIGHT
        result = self._send(command, bc.FlipItemsResponse).flipped_items[0]
        if result.status.code != ec.ISC_OK:
            raise PcbError(f"KiCad did not flip {item!r}: {result.status.error_message}")
        proto = type(item._p)()
        result.item.Unpack(proto)
        if isinstance(item, FOOTPRINT):
            item._adopt(proto)
        else:
            item._p, item._box = proto, None

    def _box_of(self, item: Any) -> Optional[BOX2I]:
        """Ask KiCad for a bounding box; every footprint's at once, since all get asked for."""
        self.flush()
        wanted = [item]
        if isinstance(item, FOOTPRINT):
            wanted = [f for f in self._load("footprints") if f._box is None]
        boxes: Dict[str, BOX2I] = {}
        for i in range(0, len(wanted), CHUNK):
            command = self._request(ec.GetBoundingBox)
            command.mode = ec.BBM_ITEM_AND_CHILD_TEXT
            for one in wanted[i : i + CHUNK]:
                command.items.add().value = one._p.id.value
            reply = self._send(command, ec.GetBoundingBoxResponse)
            for uuid, box in zip(reply.items, reply.boxes):
                boxes[uuid.value] = BOX2I(vec(box.position), vec(box.size))
        for one in wanted:
            one._box = boxes.get(one._p.id.value)
        return boxes.get(item._p.id.value)

    def BuildConnectivity(self, *_: Any) -> bool:
        self.flush()
        return True

    def SetModified(self, *_: Any) -> None:
        pass

    # --- nets
    def _nets(self) -> Dict[str, NETINFO_ITEM]:
        if self._net_items is None:
            self.flush()
            reply = self._send(bc.GetNets(board=self._doc), bc.NetsResponse)
            names = sorted({n.name for n in reply.nets} | set(self._extra_nets))
            names = [""] + [n for n in names if n]
            self._net_items = {n: NETINFO_ITEM(self, n, i) for i, n in enumerate(names)}
        return self._net_items

    def _net(self, name: str) -> NETINFO_ITEM:
        nets = self._nets()
        if name not in nets:
            nets[name] = NETINFO_ITEM(self, name, len(nets))
        return nets[name]

    def GetNetInfo(self) -> NETINFO_LIST:
        return NETINFO_LIST(self)

    def GetNetsByName(self) -> Dict[str, NETINFO_ITEM]:
        return self.GetNetInfo().NetsByName()

    def GetNetsByNetcode(self) -> Dict[int, NETINFO_ITEM]:
        return self.GetNetInfo().NetsByNetcode()

    def GetNetCount(self) -> int:
        return len(self._nets())

    def FindNet(self, key: Any) -> Optional[NETINFO_ITEM]:
        return self.GetNetInfo().GetNetItem(key)

    def GetNetcodeFromNetname(self, name: str) -> int:
        net = self.FindNet(name)
        return net.GetNetCode() if net else -1

    # --- net classes
    def _drop_net_classes(self) -> None:
        self._class_cache, self._net_class = None, {}

    def _classes(self) -> Dict[str, NETCLASS]:
        self._reread_project()
        if self._class_cache is None:
            from kipy.proto.common.commands import project_commands_pb2 as pc

            reply = self._send(pc.GetNetClasses(), pc.NetClassesResponse)
            found = {c.name: NETCLASS(c.name, c) for c in reply.net_classes}
            self._default_class = found.pop("Default", None) or NETCLASS("Default")
            self._class_cache = found
        return self._class_cache

    def _default(self) -> NETCLASS:
        self._classes()
        return self._default_class

    def GetNetClasses(self) -> Dict[str, NETCLASS]:
        return self._classes()

    def GetAllNetClasses(self) -> Dict[str, NETCLASS]:
        return {"Default": self._default(), **self._classes()}

    def _class_of(self, name: str) -> NETCLASS:
        self._reread_project()
        if not self._net_class:
            names = list(self._nets())
            for i in range(0, len(names), 2000):
                command = bc.GetNetClassForNets()
                for one in names[i : i + 2000]:
                    command.net.add().name = one
                reply = self._send(command, bc.NetClassForNetsResponse)
                for net, proto in reply.classes.items():
                    self._net_class[net] = NETCLASS(proto.name, proto)
        if name not in self._net_class:
            command = bc.GetNetClassForNets()
            command.net.add().name = name
            for net, proto in self._send(command, bc.NetClassForNetsResponse).classes.items():
                self._net_class[net] = NETCLASS(proto.name, proto)
        return self._net_class.get(name) or self._default()

    def SynchronizeNetsAndNetClasses(self, *_: Any) -> None:
        self._drop_net_classes()

    # --- layers
    def GetEnabledLayers(self) -> LSET:
        if self._layers is None:
            reply = self._send(
                bc.GetBoardEnabledLayers(board=self._doc), bc.BoardEnabledLayersResponse
            )
            self._layers = LSET(from_api(x) for x in reply.layers)
        return LSET(self._layers)

    def SetEnabledLayers(self, layers: Any) -> None:
        layers = LSET(layers)
        command = bc.SetBoardEnabledLayers(
            board=self._doc,
            copper_layer_count=max(len(layers.CuStack()), 2),
            layers=[to_api(x) for x in layers],
        )
        self.flush()
        self._send(command, bc.BoardEnabledLayersResponse)
        self._layers = None

    def GetCopperLayerCount(self) -> int:
        return len(self.GetEnabledLayers().CuStack())

    def SetCopperLayerCount(self, count: int) -> None:
        rest = [x for x in self.GetEnabledLayers() if not is_copper(x)]
        self.SetEnabledLayers(LSET([*LSET.AllCuMask(int(count)), *rest]))

    def IsLayerEnabled(self, layer: int) -> bool:
        return self.GetEnabledLayers().Contains(layer)

    def GetStandardLayerName(self, layer: int) -> str:
        return standard_layer_name(layer)

    def GetLayerName(self, layer: int) -> str:
        if layer in self._renamed:
            return self._renamed[layer]
        if layer not in self._layer_names:
            name = ""
            if layer in _FILE_NAMES and self.IsLayerEnabled(layer):
                command = bc.GetBoardLayerName(board=self._doc, layer=to_api(layer))
                name = self._send(command, bc.BoardLayerNameResponse).name
            self._layer_names[layer] = name or standard_layer_name(layer)
        return self._layer_names[layer]

    def GetLayerID(self, name: str) -> int:
        name = str(name)
        for layer in self.GetEnabledLayers():
            if self.GetLayerName(layer) == name:
                return layer
        for table in (_FILE_NAMES, _STANDARD):
            for layer, known in table.items():
                if known == name:
                    return layer
        return -1

    def SetLayerName(self, layer: int, name: str) -> bool:
        """The API cannot rename a layer; the name goes in the file when the board is saved."""
        self._renamed[int(layer)] = str(name)
        return True

    def GetLayerType(self, layer: int) -> int:
        if layer in self._retyped:
            return self._retyped[layer]
        if not is_copper(layer):
            return LT_UNDEFINED
        if not self._layer_types:
            self._read_header()
        return self._layer_types.get(layer, LT_SIGNAL)

    def SetLayerType(self, layer: int, kind: int) -> bool:
        if not is_copper(layer):
            return False
        self._retyped[int(layer)] = int(kind)
        return True

    def _read_header(self) -> None:
        """What only the file says: the layer types and the stated board thickness."""
        command = ec.SaveDocumentToString(document=self._doc)
        text = self._send(command, ec.SavedDocumentResponse).contents
        for number, kind in re.findall(r'\((\d+) "[^"]*" (\w+)', _layer_section(text)):
            known = kind in _LAYER_TYPES
            self._layer_types[int(number)] = _LAYER_TYPES.index(kind) if known else LT_SIGNAL
        thick = re.search(r"\(general\s*\(thickness ([\d.]+)\)", text)
        self._thick = round(float(thick[1]) * 1e6) if thick else 1_600_000

    # --- settings
    def GetDesignSettings(self) -> BOARD_DESIGN_SETTINGS:
        return self._settings

    def SetDesignSettings(self, other: BOARD_DESIGN_SETTINGS) -> None:
        """Take the layer setup; the rules come with the project file."""
        self.SetEnabledLayers(other.GetEnabledLayers())
        self._settings._edits.update(other._edits)

    def _origin(self, kind: int, p: Any = None) -> VECTOR2I:
        if p is None:
            command = bc.GetBoardOrigin(board=self._doc, type=kind)
            return vec(self._send(command, base.Vector2))
        command = bc.SetBoardOrigin(board=self._doc, type=kind)
        put(command.origin, p)
        self._send(command, Empty)
        return VECTOR2I(p)

    def _thickness(self) -> int:
        if not self._thick:
            self._read_header()
        return self._thick

    def GetTitleBlock(self) -> TITLE_BLOCK:
        if self._title is None:
            self._title = TITLE_BLOCK(self)
        return self._title

    # --- outline
    def _edge_paths(self) -> List[Any]:
        shapes = [x for x in self._load("drawings") if isinstance(x, PCB_SHAPE)]
        for footprint in self._load("footprints"):
            shapes += [x for x in footprint.GraphicalItems() if isinstance(x, PCB_SHAPE)]
        return [x for x in shapes if x.GetLayer() == Edge_Cuts]

    def GetBoardEdgesBoundingBox(self) -> BOX2I:
        boxes = [x.GetBoundingBox() for x in self._edge_paths()]
        return BOX2I.of([p for b in boxes for p in (b.GetPosition(), b.GetEnd())])

    def ComputeBoundingBox(self, edges_only: bool = False, *_: Any) -> BOX2I:
        if edges_only:
            return self.GetBoardEdgesBoundingBox()
        boxes = [x.GetBoundingBox() for x in self._all_items() if not isinstance(x, PCB_GROUP)]
        return BOX2I.of([p for b in boxes for p in (b.GetPosition(), b.GetEnd())])

    GetBoundingBox = ComputeBoundingBox

    def GetBoardPolygonOutlines(self, out: SHAPE_POLY_SET, *_: Any) -> bool:
        paths = [p for x in self._edge_paths() for p in graphic_paths(x._p.shape)]
        found = outline_polygons(paths)
        out.polygons.extend(found.polygons)
        return found.OutlineCount() > 0

    # --- the file
    def GetFileName(self) -> str:
        return self._path

    def SetFileName(self, path: str) -> None:
        self._path = str(path)
        self._stamp = None  # its project may differ

    def _project_file(self) -> Optional[str]:
        return str(Path(self._path).with_suffix(".kicad_pro")) if self._path else None

    def _reread_project(self) -> None:
        """Restart the headless server when the project changed, as it reads it once."""
        if self._server is None or not self._path:
            return
        stamp = project_stamp(self._path)
        if stamp == self._stamp:
            return
        self._stamp = stamp
        if not Path(self._path).with_suffix(".kicad_pro").is_file():
            return
        with self._lock:
            self.flush()
            self._send(ec.SaveDocument(document=self._doc), Empty)
            self._server.take_project(self._path)
            self._connect(self._server.restart())
            self._drop_net_classes()

    def copy_to(self, path: str) -> None:
        """Write the board as it is now to ``path``; the board and its project stay put."""
        self.flush()
        if self._server is None:
            command = ec.SaveCopyOfDocument(document=self._doc, path=str(Path(path).resolve()))
            command.options.overwrite, command.options.include_project = True, False
            self._send(command, Empty)
            return
        self._send(ec.SaveDocument(document=self._doc), Empty)
        if self._renamed or self._retyped:
            self._rewrite_layers()
        # Next to the target first, so a full disk cannot leave half a board there.
        part = f"{path}.mcp-part"
        shutil.copyfile(self._server.board_file, part)
        os.replace(part, path)

    def _rewrite_layers(self) -> None:
        file = self._server.board_file  # type: ignore[union-attr]
        text = file.read_text(encoding="utf-8")
        section = new = _layer_section(text)
        for layer, name in self._renamed.items():
            plain = _quote(_FILE_NAMES[layer])
            user = "" if name in (_FILE_NAMES[layer], "") else f" {_quote(name)}"
            new = re.sub(
                rf'(\({layer} )"[^"]*"( \w+)(?: "(?:[^"\\]|\\.)*")?\)',
                # A function, as a name may hold a backslash; it runs before the next loop.
                lambda m: f"{m[1]}{plain}{m[2]}{user})",  # noqa: B023
                new,
            )
        for layer, kind in self._retyped.items():
            new = re.sub(rf'(\({layer} "[^"]*" )\w+', rf"\g<1>{_LAYER_TYPES[kind]}", new)
        file.write_text(text.replace(section, new, 1), encoding="utf-8", newline="\n")
        self._send(ec.RevertDocument(document=self._doc), Empty)
        self._renamed.clear()
        self._retyped.clear()
        self._layer_names.clear()
        self._layer_types.clear()

    def Save(self, path: str, skip_settings: bool = False) -> bool:
        return SaveBoard(path, self, skip_settings)

    def close(self) -> None:
        if self._server is not None:
            self._server.stop()


def _quote(text: str) -> str:
    return '"' + text.replace("\\", "\\\\").replace('"', '\\"') + '"'


def _layer_section(text: str) -> str:
    start = text.find("(layers")
    depth, quoted = 0, False
    for i in range(max(start, 0), len(text)):
        c = text[i]
        if c == '"' and text[i - 1] != "\\":
            quoted = not quoted
        elif not quoted and c in "()":
            depth += 1 if c == "(" else -1
            if not depth:
                return text[start : i + 1]
    return ""


# --- module-level functions ------------------------------------------------------------


def _serve_text(name: str, text: str) -> HeadlessServer:
    cli = headless_cli()
    if cli is None:
        raise PcbError(
            "this needs KiCad 11 or later (kicad-cli api-server), or the board open in KiCad"
        )
    server = HeadlessServer(cli, name)
    server.board_file.write_text(text, encoding="utf-8", newline="\n")
    server.start()
    return server


def LoadBoard(path: str, *_: Any) -> BOARD:
    path = str(path)
    if not os.path.isfile(path):
        raise OSError(f"Unable to open {path} for reading.")
    cli = headless_cli()
    if cli is None:
        raise PcbError(
            f"opening {os.path.basename(path)} without the editor needs KiCad 11 or later"
        )
    server = HeadlessServer(cli, os.path.basename(path))
    shutil.copyfile(path, server.board_file)
    server.take_project(path)
    return BOARD(kicad=server.start(), server=server, path=path)


def NewBoard(path: str) -> BOARD:
    board = BOARD()
    board.SetFileName(path)
    return board


def live_board(kicad: Any, path: str) -> BOARD:
    """The board open in the editor behind ``kicad``, over a connection of its own."""
    from kipy import KiCad

    client = getattr(kicad, "_client", None)
    if not isinstance(getattr(client, "_socket_path", None), str):
        # Without a path kipy would connect to whatever KiCad runs on this computer.
        raise PcbError("the connection to KiCad has no socket path")
    own = KiCad(
        socket_path=client._socket_path,
        kicad_token=client._kicad_token,
        timeout_ms=LIVE_TIMEOUT_MS,
    )
    return BOARD(kicad=own, path=path)


def SaveBoard(path: str, board: BOARD, skip_settings: bool = False) -> bool:
    """Write the board to ``path``; True when done. A live board only sends its edits."""
    path = os.path.abspath(str(path))
    if board.live:
        board.flush()
        # Commands save after an edit. In the editor the file is the user's to save, which
        # save_project does on request.
        if not (os.path.exists(path) and os.path.samefile(path, board._path)):
            board.copy_to(path)
        return True
    board.copy_to(path)
    board._settings.write(path)
    pro = Path(path).with_suffix(".kicad_pro")
    own = board._server.board_file.with_suffix(".kicad_pro")
    if not skip_settings and not pro.exists() and own.is_file():
        shutil.copyfile(own, pro)
    if not board._path:
        board._path = path
    return True


class PCB_IO_MGR:
    KICAD_SEXP = 1

    @staticmethod
    def Save(_kind: int, path: str, board: BOARD, *_: Any) -> None:
        board.copy_to(path)


_library: Dict[Tuple[str, str], Tuple[int, Any]] = {}
_library_server: Optional[HeadlessServer] = None


def FootprintLoad(library: str, name: str, *_: Any) -> Optional[FOOTPRINT]:
    """A footprint from a ``.pretty`` folder, not yet on a board.

    KiCad reads the file: it is put on a scratch board in a server of its own, since the
    API has no call that loads a footprint from a library.
    """
    global _library_server
    file = Path(library) / f"{name}.kicad_mod"
    if not file.is_file():
        return None
    key, stamp = (str(file.parent), name), file.stat().st_mtime_ns
    if key not in _library or _library[key][0] != stamp:
        body = file.read_text(encoding="utf-8")
        if body.lstrip().startswith("(module"):
            body = body.replace("(module", "(footprint", 1)
        text = f"{_BLANK.rstrip()[:-1]}\n{body}\n)\n"
        if _library_server is None or not _library_server.alive:
            _library_server = _serve_text("library.kicad_pcb", text)
            scratch = BOARD(kicad=_library_server.kicad, server=_library_server)
        else:
            _library_server.board_file.write_text(text, encoding="utf-8", newline="\n")
            scratch = BOARD(kicad=_library_server.kicad, server=_library_server)
            scratch._send(ec.RevertDocument(document=scratch._doc), Empty)
        found = scratch.GetFootprints()
        if not found:
            raise PcbError(f"KiCad read no footprint from {file}")
        _library[key] = (stamp, found[0]._p)
    footprint = FOOTPRINT(None, _library[key][1]).Duplicate()
    footprint._hint = None
    return footprint


class ZONE_FILLER:
    def __init__(self, board: BOARD, *_: Any) -> None:
        self._board = board

    def Fill(self, zones: Any = None, *_: Any) -> bool:
        board = self._board
        board._reread_project()
        board.flush()
        board._send(bc.RefillZones(board=board._doc), Empty)
        board._wait_idle()
        board._items.pop("zones", None)
        return True


def _wait_idle(self: BOARD, tries: int = 600) -> None:
    """The editor answers "busy" while it fills; wait until it listens again."""
    import time

    for _ in range(tries):
        try:
            self._send(bc.GetNets(board=self._doc), bc.NetsResponse)
            return
        except Exception as exc:
            if "busy" not in str(exc).lower():
                raise
            time.sleep(0.2)
    raise PcbError("KiCad is still busy filling zones")


BOARD._wait_idle = _wait_idle  # type: ignore[attr-defined]


def ExportSpecctraDSN(board: BOARD, path: str) -> bool:
    """Write a Specctra DSN. kicad-cli does it, from the board as it is now."""
    import subprocess
    import tempfile

    cli = headless_cli()
    with tempfile.TemporaryDirectory(prefix="kicad-mcp-") as folder:
        name = Path(board._path or "board.kicad_pcb").name
        copy = Path(folder) / name
        board.copy_to(str(copy))
        for suffix in (".kicad_pro", ".kicad_dru"):
            side = Path(board._path).with_suffix(suffix) if board._path else None
            if side and side.is_file():
                shutil.copyfile(side, copy.with_suffix(suffix))
        if cli is None:  # KiCad 9/10, with the board open in the editor
            from kicad_api import pcb_legacy

            old = pcb_legacy.module()
            return bool(old.ExportSpecctraDSN(old.LoadBoard(str(copy)), str(path)))
        done = subprocess.run(
            [cli, "pcb", "export", "specctra", "--output", str(path), str(copy)],
            capture_output=True,
            text=True,
            timeout=600,
            stdin=subprocess.DEVNULL,
            creationflags=windows_no_console_flags(),
        )
    if done.returncode or not os.path.isfile(path):
        raise PcbError((done.stderr or done.stdout or "kicad-cli wrote no DSN").strip())
    return True


def ImportSpecctraSES(board: BOARD, path: str) -> bool:
    """Replace the board's unlocked tracks and vias by those of a routed session."""
    names = {board.GetLayerName(x): x for x in board.GetEnabledLayers().CuStack()}
    wires, vias = read_session(Path(path).read_text(encoding="utf-8", errors="replace"))
    unknown = {w.layer for w in wires} - set(names)
    if unknown:
        raise PcbError(f"the session uses layers the board lacks: {', '.join(sorted(unknown))}")
    kept = set()
    for item in board.GetTracks():
        if item.IsLocked():
            kept.add(_place_key(item))
        else:
            board.Delete(item)
    for wire in wires:
        track = PCB_TRACK(board)
        track.SetStart(VECTOR2I(*wire.start))
        track.SetEnd(VECTOR2I(*wire.end))
        track.SetWidth(wire.width)
        track.SetLayer(names[wire.layer])
        _add_routed(board, track, wire.net, kept)
    for one in vias:
        via = _items.PCB_VIA(board)
        via.SetPosition(VECTOR2I(*one.at))
        default = board._class_of(one.net)
        via.SetWidth(one.diameter or default.GetViaDiameter())
        via.SetDrill(one.drill or default.GetViaDrill())
        if one.first in names and one.last in names:
            via.SetLayerPair(names[one.first], names[one.last])
            if {names[one.first], names[one.last]} != {F_Cu, B_Cu}:
                via.SetViaType(_items.VIATYPE_BLIND)
        _add_routed(board, via, one.net, kept)
    board.flush("Import routes")
    return True


def _place_key(item: Any) -> Any:
    ends = sorted([tuple(item.GetStart()), tuple(item.GetEnd())])
    return item.GetClass(), item.GetLayer(), *ends


def _add_routed(board: BOARD, item: Any, net: str, kept: set) -> None:
    if _place_key(item) in kept:
        return
    item.SetNet(board._net(net))
    board.Add(item)


def GetBuildVersion() -> str:
    """The version of the KiCad in use."""
    import subprocess

    from utils.kicad_cli import resolve_kicad_cli

    cli = resolve_kicad_cli()
    if cli is None:
        raise PcbError("KiCad was not found")
    done = subprocess.run(
        [cli, "version"],
        capture_output=True,
        text=True,
        timeout=60,
        stdin=subprocess.DEVNULL,
        creationflags=windows_no_console_flags(),
    )
    return done.stdout.strip()


Version = GetBuildVersion


def GetBoard() -> None:
    return None


def Refresh() -> None:
    pass
