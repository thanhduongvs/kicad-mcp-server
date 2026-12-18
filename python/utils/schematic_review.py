"""Review a schematic the way a colleague would: from the netlist, against common practice.

KiCad's electrical rules check knows pin types only, and most library symbols
leave their pins passive. These checks read pin names, values, and how parts
are joined instead, so they catch a supply pin on a signal or a label that
never left its sheet. Every finding has an id that can be put on an ignore list.
"""

import re
from collections import defaultdict
from typing import Any, Callable, Dict, Iterable, List, NamedTuple, Optional, Set, Tuple

from utils.kicad_netlist import Netlist
from utils.place_spread import is_ground

Pin = Tuple[str, str]  # reference, number


class Finding(NamedTuple):
    rule: str
    severity: str  # error, warning, info
    at: str  # what makes the id unique: a pin, part or net
    message: str
    fix: str
    parts: Tuple[str, ...] = ()
    nets: Tuple[str, ...] = ()

    @property
    def id(self) -> str:
        return f"{self.rule}:{self.at}"


# -- names and values ------------------------------------------------------

SUPPLY_PIN = re.compile(
    r"(?:[ADPSIO]?V(?:DD|CC)(?:[ADPQ]|IO|USB|\d)?\w*|V(?:BAT|BUS|SYS|IN|IO|LOGIC)\d*|V\+|"
    r"[+]?\d+V\d*|P\d+V\d+\w*|[ADP]VIN)",
    re.I,
)
GROUND_PIN = re.compile(r"(?:[ADPSE]?GND[ADP]?\d*|V?SS[ADP]?\d*|[AD]?VSS[ADP]?|E?PAD|EP)", re.I)
RAIL = re.compile(
    r"[+]?\d+V\d*\w*|[+]?V?\d+[.]\d+V?|P\d+V\d*\w*|[ADPSIO]?V(?:DD|CC|EE)\w*|V(?:BAT|BUS|SYS|IN|OUT|MOT)\w*|"
    r"(?:PWR|POWER|VIN|SUPPLY|BATT?)(?:[_+]\w*)?|[+]\w*|\d+V\w*",
    re.I,
)
OUTPUT_PIN = re.compile(r"(?:D?OUT|AOUT|SDO|DO|Q|DATA)\d*", re.I)
CONTROL = re.compile(
    r"(?:^|_)(?:N?EN|ENABLE|KEY|BTN|SW|ON|OFF|OK|GOOD|PG|DET|CTRL|SENSE?|FB|LED|ADC|INT|IRQ|SCL|SDA)\d*$",
    re.I,
)
LED_WORDS = re.compile(r"\bLED\b|light.emitting", re.I)
UNITS = {"p": 1e-12, "n": 1e-9, "u": 1e-6, "µ": 1e-6, "μ": 1e-6, "m": 1e-3}
TENS = {"r": 1.0, "k": 1e3, "m": 1e6, "g": 1e9, "": 1.0, "ω": 1.0}


def leaf(net: str) -> str:
    return net.rsplit("/", 1)[-1]


def automatic(net: str) -> bool:
    """Named by KiCad after a pin, not by a label."""
    return net.startswith(("Net-(", "unconnected-("))


def ohms(value: str) -> Optional[float]:
    """5.1K, 4K7, 0R, 330R, 10k/1%, 100 -> ohms."""
    text = re.split(r"[\s/,]", value.strip())[0].replace("Ω", "r").replace("ohm", "r")
    m = re.fullmatch(r"(\d+(?:\.\d+)?)([rkmgRKMG]?)(\d*)[rR]?", text)
    if not m:
        return None
    whole, unit, rest = m.groups()
    scale = 1e-3 if unit == "m" else TENS[unit.lower()]
    return float(f"{whole}.{rest}" if rest else whole) * scale


def farads(value: str) -> Optional[float]:
    m = re.match(r"\s*(\d+(?:\.\d+)?)\s*([pnuµμm])(\d*)\s*F?", value)
    if not m:
        return None
    number = f"{m.group(1)}.{m.group(3)}" if m.group(3) else m.group(1)
    return float(number) * UNITS[m.group(2)]


def rated_volts(value: str) -> Optional[float]:
    m = re.search(r"(\d+(?:\.\d+)?)\s*(k?)V\b", value, re.I)
    return float(m.group(1)) * (1000 if m.group(2) else 1) if m else None


def rail_volts(net: str) -> Optional[float]:
    """The voltage a rail's name states: P3V3, +5V, 12V, VBUS."""
    name = leaf(net).upper()
    m = re.search(r"(?<!\d)(\d+)V(\d*)", name)
    if m:
        return float(f"{m.group(1)}.{m.group(2) or 0}")
    if "VBUS" in name:
        return 5.0
    if re.match(r"V?BAT", name):
        return 4.2
    return None


def _si(value: float, unit: str) -> str:
    for scale, letter in ((1e6, "M"), (1e3, "k"), (1, ""), (1e-6, "u"), (1e-9, "n"), (1e-12, "p")):
        if value >= scale:
            return f"{value / scale:.3g} {letter}{unit}"
    return f"{value:g} {unit}"


# -- the circuit -----------------------------------------------------------


class Circuit:
    """Parts and nets with the questions the checks ask."""

    def __init__(self, netlist: Netlist) -> None:
        self.parts = {
            c["reference"]: c for c in netlist.components if c["reference"] and not c.get("dnp")
        }
        self.every = {c["reference"]: c for c in netlist.components}
        self._files = {
            str(c.get("sheetname")): str(c.get("sheetfile") or "") for c in netlist.components
        }
        self.net_of: Dict[Pin, str] = {
            pin: net for pin, net in netlist.pad_nets.items() if pin[0] in self.parts
        }
        self.names = {pin: name_type[0] for pin, name_type in netlist.pins.items()}
        self.types = {pin: name_type[1] for pin, name_type in netlist.pins.items()}
        self.all_pins: Dict[str, List[Pin]] = defaultdict(list)  # also of parts not fitted
        for pin, net in netlist.pad_nets.items():
            self.all_pins[net].append(pin)
        self.pins: Dict[str, List[Pin]] = defaultdict(list)
        self.of_part: Dict[str, List[Pin]] = defaultdict(list)
        for pin, net in self.net_of.items():
            self.pins[net].append(pin)
            self.of_part[pin[0]].append(pin)
        self.grounds = {n for n in self.pins if is_ground(leaf(n))}
        self.rails = {n for n in self.pins if n not in self.grounds and self._is_rail(n)}

    def _is_rail(self, net: str) -> bool:
        if net.startswith("unconnected-("):
            return False
        name = leaf(net)
        if not automatic(net) and RAIL.fullmatch(name) and not CONTROL.search(name):
            return True
        return any(self.types.get(p, "").startswith("power_out") for p in self.pins[net])

    def sheet_file(self, net: str) -> str:
        """The file of the sheet a local label is on; empty on the top sheet."""
        above = net.split("/")[:-1]
        return self._files.get(above[-1], "") if above and above[-1] else ""

    def kind(self, ref: str) -> str:
        """R, C, L, D, Q, U ... from the reference; ferrites count as L."""
        letters = re.match(r"[A-Za-z]*", ref)
        prefix = letters.group(0).upper() if letters else ""
        return {"FB": "L", "RN": "RN", "RV": "RV", "CN": "J", "CON": "J", "P": "J", "CV": "C"}.get(
            prefix, prefix
        )

    def value(self, ref: str) -> str:
        return str(self.every.get(ref, {}).get("value") or "")

    def two(self, ref: str) -> Optional[Tuple[str, str]]:
        """The two nets of a two-pin part."""
        nets = [self.net_of[p] for p in self.of_part[ref]]
        return (nets[0], nets[1]) if len(nets) == 2 else None

    def across(self, net: str, kinds: Iterable[str]) -> List[Tuple[str, str]]:
        """(part, net on its other side) for two-pin parts of these kinds on a net."""
        kinds = set(kinds)
        out = []
        for ref, _number in self.pins.get(net, ()):
            ends = self.two(ref) if self.kind(ref) in kinds else None
            if ends and ends[0] != ends[1]:
                out.append((ref, ends[1] if ends[0] == net else ends[0]))
        return out

    def path_to(
        self, net: str, goal: Callable[[str], bool], most_ohms: float = 1e12, depth: int = 4
    ) -> Optional[float]:
        """Least resistance to a net that meets ``goal``, through R, L, fuses and diodes."""
        best: Optional[float] = None
        seen = {net: 0.0}
        row = [net]
        for _ in range(depth + 1):
            following = []
            for at in row:
                if goal(at):
                    best = seen[at] if best is None else min(best, seen[at])
                    continue
                for ref, other in self.across(at, ("R", "L", "F", "D", "JP")):
                    r = ohms(self.value(ref)) if self.kind(ref) == "R" else 0.0
                    total = seen[at] + (r or 0.0)
                    if total <= most_ohms and total < seen.get(other, 1e30):
                        seen[other] = total
                        following.append(other)
            row = following
        return best

    def to_rail(self, net: str, most: float = 1e12) -> Optional[float]:
        return self.path_to(net, lambda n: n in self.rails, most)

    def to_ground(self, net: str, most: float = 1e12) -> Optional[float]:
        return self.path_to(net, lambda n: n in self.grounds, most)

    def pulls(self, net: str, goals: Set[str]) -> List[str]:
        """Resistors from a net straight to one of ``goals``."""
        return sorted(r for r, other in self.across(net, "R") if other in goals)

    def caps_to_ground(self, net: str) -> List[str]:
        return sorted(r for r, other in self.across(net, "C") if other in self.grounds)

    def label(self, pin: Pin) -> str:
        name = self.names.get(pin, "")
        return f"{pin[0]}.{pin[1]}" + (f" ({name})" if name else "")

    def chips(self) -> List[str]:
        return [r for r in self.parts if self.kind(r) in ("U", "IC", "M", "MOD")]


# -- the checks ------------------------------------------------------------


def _supply_pins(c: Circuit) -> List[Finding]:
    """Supply and ground pins that are not on a supply or on ground."""
    out = []
    for pin, net in sorted(c.net_of.items()):
        ref, number = pin
        if c.kind(ref) not in ("U", "IC", "M", "MOD", "D") or net.startswith("unconnected-("):
            continue
        name = c.names.get(pin, "").replace("~{", "").replace("}", "")
        if GROUND_PIN.fullmatch(name) and not is_ground(leaf(net)):
            if c.to_ground(net, 1.0) is None:
                out.append(
                    Finding(
                        "ground_pin",
                        "error",
                        f"{ref}.{number}",
                        f"{c.label(pin)} is on {net}, which is not ground",
                        "Wire the pin to ground, or check the pin numbers of the symbol",
                        (ref,),
                        (net,),
                    )
                )
        elif SUPPLY_PIN.fullmatch(name) and net not in c.rails:
            if any(c.kind(p[0]) == "J" for p in c.pins[net]) or c.types.get(pin) == "power_out":
                continue
            r = c.to_rail(net)
            if net in c.grounds:
                text = f"{c.label(pin)} is on {net}, which is ground"
            elif r is None:
                text = f"{c.label(pin)} is on {net}, which no supply reaches"
            else:
                continue
            swapped = next(
                (
                    q
                    for q in c.of_part[ref]
                    if c.net_of[q] in c.rails and OUTPUT_PIN.fullmatch(c.names.get(q, ""))
                ),
                None,
            )
            if swapped:
                text += f", while {c.label(swapped)} is on the supply {c.net_of[swapped]}"
            out.append(
                Finding(
                    "supply_pin",
                    "error",
                    f"{ref}.{number}",
                    text,
                    (
                        "The two pins look swapped: exchange them in the symbol or the wiring"
                        if swapped
                        else "Wire the pin to its supply"
                    ),
                    (ref,),
                    (net,) + ((c.net_of[swapped],) if swapped else ()),
                )
            )
    return out


def _labels(c: Circuit) -> List[Finding]:
    """The same label on nets that are not joined, and nets that end in one pin."""
    out = []
    by_leaf: Dict[str, List[str]] = defaultdict(list)
    for net in c.all_pins:
        if not automatic(net):
            by_leaf[leaf(net)].append(net)
    told: Set[str] = set()
    for name, nets in sorted(by_leaf.items()):
        if len(nets) < 2 or len({c.sheet_file(n) or n for n in nets}) == 1:
            continue  # one sheet used several times has its own net in each
        alone = [n for n in nets if len(c.all_pins[n]) == 1]
        told |= set(nets)
        out.append(
            Finding(
                "label_not_joined",
                "error" if alone else "warning",
                name,
                f"{name} is {len(nets)} separate nets: "
                + "; ".join(f"{n} ({len(c.all_pins[n])} pins)" for n in sorted(nets)),
                "A local label stays on its sheet. Use a global or hierarchical label on every "
                "sheet if these are one net; rename one if they are not",
                tuple(sorted({p[0] for n in alone for p in c.all_pins[n]})),
                tuple(sorted(nets)),
            )
        )
    for net, pins in sorted(c.all_pins.items()):
        if len(pins) == 1 and net not in told and not net.startswith("unconnected-("):
            out.append(
                Finding(
                    "single_pin_net",
                    "info" if c.kind(pins[0][0]) in ("J", "TP", "T", "H", "MH") else "warning",
                    net,
                    f"{net} reaches only {c.label(pins[0])}",
                    "Finish the connection, or put a no-connect flag on the pin",
                    (pins[0][0],),
                    (net,),
                )
            )
    alike: Dict[str, Set[str]] = defaultdict(set)
    for name in by_leaf:
        signs = "".join(ch for ch in (name[0], name[-1]) if ch in "+-")
        plain = re.sub(r"[^A-Za-z0-9]", "", name).upper() + signs
        alike[plain.replace("O", "0").replace("I", "1")].add(name)
    for key, names in sorted(alike.items()):
        if len(names) > 1:
            listed = sorted(names)
            out.append(
                Finding(
                    "similar_names",
                    "warning",
                    listed[0],
                    "These labels differ only in how they are written: " + ", ".join(listed),
                    "Use one spelling if they are one net",
                    (),
                    tuple(n for name in listed for n in by_leaf[name]),
                )
            )
    return out


def _decoupling(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.chips()):
        nets: Dict[str, List[Pin]] = defaultdict(list)
        for pin in c.of_part[ref]:
            name = c.names.get(pin, "")
            if c.types.get(pin) == "power_in" or SUPPLY_PIN.fullmatch(name):
                net = c.net_of[pin]
                if net not in c.grounds and not GROUND_PIN.fullmatch(name):
                    nets[net].append(pin)
        for net, pins in sorted(nets.items()):
            if net.startswith("unconnected-(") or c.caps_to_ground(net):
                continue
            if net not in c.rails and c.to_rail(net) is None:
                continue  # reported as a supply pin without a supply
            out.append(
                Finding(
                    "decoupling",
                    "warning",
                    f"{ref}:{net}",
                    f"{net} feeds {', '.join(c.label(p) for p in pins)} and has no capacitor to "
                    "ground",
                    "Add 100 nF next to the pin, and whatever bulk capacitance the datasheet asks",
                    (ref,),
                    (net,),
                )
            )
    for net in sorted(c.rails):
        users = sorted({p[0] for p in c.pins[net] if p[0] in set(c.chips())})
        caps = c.caps_to_ground(net)
        if len(users) > len(caps) > 0:
            out.append(
                Finding(
                    "few_capacitors",
                    "info",
                    net,
                    f"{net} feeds {len(users)} chips ({', '.join(users)}) with {len(caps)} "
                    f"capacitors ({', '.join(caps)})",
                    "Plan one capacitor next to every chip",
                    tuple(users),
                    (net,),
                )
            )
    return out


def _i2c(c: Circuit) -> List[Finding]:
    out = []
    for net in sorted(c.pins):
        pins = c.pins[net]
        name = leaf(net).upper()
        hit = re.search(r"(?:^|[^A-Z0-9])(SDA|SCL)(?:$|[^A-Z])", name.replace("/", "_"))
        if automatic(net) or not hit or "I2S" in name or "DMIC" in name:
            continue
        chips = {p[0] for p in pins if c.kind(p[0]) in ("U", "IC", "M", "MOD")}
        ups = c.pulls(net, c.rails)
        if len(chips) + sum(1 for p in pins if c.kind(p[0]) == "J") < 2:
            continue
        if not ups:
            out.append(
                Finding(
                    "i2c_pullup",
                    "error",
                    net,
                    f"{net} has no pull-up resistor",
                    "Add 2.2k to 10k to the supply of the bus, unless a module on the connector "
                    "has them",
                    tuple(sorted(chips)),
                    (net,),
                )
            )
            continue
        values = [ohms(c.value(r)) for r in ups]
        known = [v for v in values if v]
        total = 1 / sum(1 / v for v in known) if known else None
        if total is not None and (len(ups) > 1 or not 900 <= total <= 20000):
            out.append(
                Finding(
                    "i2c_pullup",
                    "warning" if not 900 <= total <= 20000 else "info",
                    net,
                    f"{net} is pulled up by {', '.join(ups)}: {_si(total, 'ohm')} together",
                    "Keep the total between about 1k and 10k; stronger for 400 kHz and long wires",
                    tuple(ups),
                    (net,),
                )
            )
        rails = {other for r, other in c.across(net, "R") if r in ups}
        if len(rails) > 1:
            out.append(
                Finding(
                    "i2c_two_rails",
                    "warning",
                    net,
                    f"{net} is pulled up to different supplies: {', '.join(sorted(rails))}",
                    "Pull a bus up to one supply, or use a level shifter",
                    tuple(ups),
                    (net,),
                )
            )
    return out


RESET_PIN = re.compile(
    r"(?:N?RST(?:N|B)?|N?RESET(?:N|B)?|CHIP_PU|CHIP_EN|EN|ENABLE|N?SHDN|CE)\d*", re.I
)


def _resets(c: Circuit) -> List[Finding]:
    """Reset and enable inputs that nothing holds at a level."""
    out = []
    for pin, net in sorted(c.net_of.items()):
        ref = pin[0]
        name = c.names.get(pin, "").replace("~{", "").replace("}", "")
        if c.kind(ref) not in ("U", "IC", "M", "MOD") or not RESET_PIN.fullmatch(name):
            continue
        if net in c.rails or net in c.grounds:
            continue
        if net.startswith("unconnected-(") or len(c.pins[net]) == 1:
            out.append(
                Finding(
                    "floating_input",
                    "warning",
                    f"{ref}.{pin[1]}",
                    f"{c.label(pin)} is not connected",
                    "Tie it to the level the datasheet asks for, unless it has an internal pull",
                    (ref,),
                    (net,),
                )
            )
            continue
        held = c.pulls(net, c.rails | c.grounds)
        driven = [
            p
            for p in c.pins[net]
            if p[0] != ref and c.types.get(p, "") in ("output", "power_out", "tri_state")
        ]
        esp = "ESP32" in c.value(ref).upper() and name.upper() in ("CHIP_PU", "EN", "CHIP_EN")
        if not held and not driven:
            others = [c.label(p) for p in c.pins[net] if p[0] != ref]
            out.append(
                Finding(
                    "floating_input",
                    "error" if esp else "info",
                    f"{ref}.{pin[1]}",
                    f"{c.label(pin)} has no pull-up or pull-down on {net}"
                    + (f"; it depends on {', '.join(others)}" if others else ""),
                    "Add a resistor, so that the pin has a level before firmware drives it",
                    (ref,),
                    (net,),
                )
            )
        elif esp:
            caps = [farads(c.value(r)) or 0.0 for r in c.caps_to_ground(net)]
            rs = [ohms(c.value(r)) or 0.0 for r in held]
            if not caps:
                out.append(
                    Finding(
                        "reset_rc",
                        "warning",
                        f"{ref}.{pin[1]}",
                        f"{c.label(pin)} has no capacitor to ground on {net}",
                        "Espressif asks for an RC delay (10k and 1 uF), so the chip starts after "
                        "its supply is up",
                        (ref,),
                        (net,),
                    )
                )
            elif rs and max(rs) * sum(caps) < 5e-4:
                out.append(
                    Finding(
                        "reset_rc",
                        "warning",
                        f"{ref}.{pin[1]}",
                        f"The RC delay on {net} is only {max(rs) * sum(caps) * 1000:.2g} ms",
                        "Espressif suggests 10k and 1 uF; a supervisor's power-good output is "
                        "as good",
                        (ref,),
                        (net,),
                    )
                )
    return out


def _crystals(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.parts):
        if c.kind(ref) not in ("Y", "X", "XTAL") and not re.search(
            r"\bcrystal\b", str(c.parts[ref].get("description") or ""), re.I
        ):
            continue
        nets = sorted({c.net_of[p] for p in c.of_part[ref]} - c.grounds - c.rails)
        nets = [n for n in nets if not n.startswith("unconnected-(")]
        if len(nets) != 2:
            continue  # an oscillator module, or not wired yet
        loads = []
        for net in nets:
            caps = c.caps_to_ground(net)
            for _r, other in c.across(net, ("R", "L")):
                if other != nets[0] and other != nets[1]:
                    caps += c.caps_to_ground(other)
            if not caps:
                out.append(
                    Finding(
                        "crystal_load",
                        "warning",
                        f"{ref}:{net}",
                        f"{ref} has no load capacitor on {net}",
                        "Add one, unless the chip has them inside (some do: see its datasheet)",
                        (ref,),
                        (net,),
                    )
                )
            loads.append(sum(farads(c.value(r)) or 0.0 for r in caps))
        if min(loads) > 0:
            load = loads[0] * loads[1] / (loads[0] + loads[1]) + 3e-12
            uneven = abs(loads[0] - loads[1]) > 0.2 * max(loads)
            out.append(
                Finding(
                    "crystal_load",
                    "warning" if uneven else "info",
                    ref,
                    f"{ref} sees about {load * 1e12:.0f} pF "
                    f"({loads[0] * 1e12:.0f} and {loads[1] * 1e12:.0f} pF in series, plus 3 pF of "
                    "tracks and pins)",
                    "This has to match the load capacitance in the crystal's datasheet",
                    (ref,),
                    tuple(nets),
                )
            )
    return out


def _usb_c(c: Circuit) -> List[Finding]:
    out = []
    for pin, net in sorted(c.net_of.items()):
        ref = pin[0]
        name = c.names.get(pin, "").upper()
        if c.kind(ref) not in ("J", "USB") or name not in ("CC1", "CC2", "CC"):
            continue
        chips = [p for p in c.pins[net] if c.kind(p[0]) in ("U", "IC")]
        downs = c.pulls(net, c.grounds)
        ups = c.pulls(net, c.rails)
        both = [p for p in c.pins[net] if c.names.get(p, "").upper() in ("CC1", "CC2") and p != pin]
        if both and any(p[0] == ref for p in both):
            out.append(
                Finding(
                    "usb_cc",
                    "error",
                    f"{ref}.{pin[1]}",
                    f"{c.label(pin)} shares {net} with the other CC pin",
                    "CC1 and CC2 need a resistor each, or cables with an e-marker give no power",
                    (ref,),
                    (net,),
                )
            )
        elif not downs and not ups and not chips:
            out.append(
                Finding(
                    "usb_cc",
                    "error",
                    f"{ref}.{pin[1]}",
                    f"{c.label(pin)} has no resistor: a C-to-C cable gives no power",
                    "Add 5.1k to ground on each CC pin",
                    (ref,),
                    (net,),
                )
            )
        elif downs:
            value = ohms(c.value(downs[0]))
            if value is not None and not 4590 <= value <= 5610:
                out.append(
                    Finding(
                        "usb_cc",
                        "warning",
                        f"{ref}.{pin[1]}",
                        f"{downs[0]} on {c.label(pin)} is {_si(value, 'ohm')}",
                        "A device that takes power uses 5.1k",
                        (ref, downs[0]),
                        (net,),
                    )
                )
    return out


def _uart(c: Circuit) -> List[Finding]:
    out = []
    for net in sorted(c.pins):
        for word, name in (
            (r"U?(?:ART)?\d*_?TXD?\d*", "transmit"),
            (r"U?(?:ART)?\d*_?RXD?\d*", "receive"),
        ):
            same = [
                p
                for p in c.pins[net]
                if c.kind(p[0]) in ("U", "IC", "M", "MOD")
                and re.fullmatch(word, c.names.get(p, ""), re.I)
            ]
            if len({p[0] for p in same}) > 1:
                out.append(
                    Finding(
                        "uart_direction",
                        "error",
                        f"{net}:{name}",
                        f"{net} joins two {name} pins: " + ", ".join(c.label(p) for p in same),
                        "Cross them: TX of one to RX of the other",
                        tuple(p[0] for p in same),
                        (net,),
                    )
                )
    return out


def _leds(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.parts):
        part = c.parts[ref]
        text = f"{part.get('value')} {part.get('description')}"
        ends = c.two(ref)
        if c.kind(ref) not in ("D", "LED") or not ends or not LED_WORDS.search(text):
            continue
        if any(c.across(net, "R") for net in ends if net not in c.rails | c.grounds):
            continue
        if any(
            re.search(r"LED|IOUT|ISINK", c.names.get(p, ""), re.I)
            for n in ends
            for p in c.pins[n]
            if p[0] != ref
        ):
            continue  # a driver's output sets the current
        out.append(
            Finding(
                "led_resistor",
                "warning",
                ref,
                f"{ref} has no resistor in series ({ends[0]} to {ends[1]})",
                "Add one, unless a constant-current driver feeds it",
                (ref,),
                ends,
            )
        )
    return out


def _gates(c: Circuit) -> List[Finding]:
    out = []
    for pin, net in sorted(c.net_of.items()):
        ref = pin[0]
        name = c.names.get(pin, "").upper()
        if c.kind(ref) != "Q" or name != "G":
            continue
        held = c.to_ground(net, 2e6) is not None or c.to_rail(net, 2e6) is not None
        if not held:
            out.append(
                Finding(
                    "floating_gate",
                    "warning",
                    f"{ref}.{pin[1]}",
                    f"Nothing holds {c.label(pin)} off while its driver starts up ({net})",
                    "Add 10k to 100k from the gate to the source",
                    (ref,),
                    (net,),
                )
            )
    return out


def _capacitor_ratings(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.parts):
        ends = c.two(ref) if c.kind(ref) == "C" else None
        if not ends:
            continue
        volts = [0.0 if n in c.grounds else rail_volts(n) for n in ends if n in c.grounds | c.rails]
        if len(volts) < 2 or None in volts:
            continue
        seen = abs((volts[0] or 0.0) - (volts[1] or 0.0))
        rated = rated_volts(c.value(ref)) or next(
            (
                v
                for k, text in (c.parts[ref].get("fields") or {}).items()
                if k.lower() in ("voltage", "voltage rating", "rated voltage")
                for v in [rated_volts(str(text))]
                if v
            ),
            None,
        )
        if rated is None or seen == 0:
            continue
        size = farads(c.value(ref)) or 0.0
        if rated < seen:
            severity, text = "error", f"is rated {rated:g} V but sees {seen:g} V"
        elif rated < 1.5 * seen and size >= 1e-6:
            severity, text = "warning", f"is rated {rated:g} V and sees {seen:g} V"
        else:
            continue
        out.append(
            Finding(
                "capacitor_voltage",
                severity,
                ref,
                f"{ref} ({c.value(ref)}) {text}",
                "Take twice the voltage for ceramic capacitors: near their rating they keep less "
                "than half of their capacitance",
                (ref,),
                ends,
            )
        )
    return out


def _shorted(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.parts):
        ends = c.two(ref)
        if ends and ends[0] == ends[1] and c.kind(ref) in ("R", "C", "L", "D", "F"):
            out.append(
                Finding(
                    "shorted_part",
                    "warning",
                    ref,
                    f"Both pins of {ref} ({c.value(ref)}) are on {ends[0]}",
                    "Check the wiring around it",
                    (ref,),
                    (ends[0],),
                )
            )
    return out


# pins read at reset: name, level that causes trouble, what happens then
STRAPS = {
    "ESP32-S3": (
        ("GPIO45", "rail", "the flash supply (VDD_SPI) starts at 1.8 V instead of 3.3 V"),
        ("GPIO46", "rail", "the chip cannot enter download mode"),
        ("GPIO0", "ground", "the chip starts in download mode every time"),
    ),
    "ESP32-C3": (("GPIO9", "ground", "the chip starts in download mode every time"),),
    "ESP32-": (
        ("GPIO12", "rail", "the flash supply (VDD_SDIO) starts at 1.8 V instead of 3.3 V"),
        ("GPIO0", "ground", "the chip starts in download mode every time"),
    ),
}


def _straps(c: Circuit) -> List[Finding]:
    out = []
    for ref in sorted(c.chips()):
        value = c.value(ref).upper()
        family = next((k for k in STRAPS if k in value), None)
        if family is None or (family == "ESP32-" and re.search(r"ESP32-[A-Z]\d", value)):
            continue
        for pin_name, bad, effect in STRAPS[family]:
            for pin in c.of_part[ref]:
                if pin_name not in re.split(r"[/_\s]", c.names.get(pin, "").upper()):
                    continue
                net = c.net_of[pin]
                goal = c.rails if bad == "rail" else c.grounds
                pulls = c.pulls(net, goal)
                if net in goal or pulls:
                    by = f"through {', '.join(pulls)}" if pulls else "directly"
                    out.append(
                        Finding(
                            "strapping_pin",
                            "warning",
                            f"{ref}.{pin[1]}",
                            f"{c.label(pin)} is tied to {'a supply' if bad == 'rail' else 'ground'} "
                            f"{by}: at reset {effect}",
                            "Move the resistor or the signal to another pin",
                            (ref, *pulls),
                            (net,),
                        )
                    )
    return out


def _footprints(c: Circuit, pads: Dict[str, Set[str]]) -> List[Finding]:
    """Symbol pins that have no pad of their number on the board."""
    out = []
    for ref in sorted(c.parts):
        own = pads.get(ref)
        if own is None:
            continue
        missing = sorted(
            number
            for (r, number) in c.of_part[ref]
            if number not in own and not c.net_of[(r, number)].startswith("unconnected-(")
        )
        if missing:
            out.append(
                Finding(
                    "pin_without_pad",
                    "error",
                    ref,
                    f"{ref}: the footprint has no pad for pin {', '.join(missing)}",
                    "The symbol and the footprint number their pins differently: correct one",
                    (ref,),
                    tuple(c.net_of[(ref, n)] for n in missing),
                )
            )
    return out


CHECKS: Tuple[Callable[[Circuit], List[Finding]], ...] = (
    _supply_pins,
    _labels,
    _decoupling,
    _i2c,
    _resets,
    _crystals,
    _usb_c,
    _uart,
    _leds,
    _gates,
    _capacitor_ratings,
    _shorted,
    _straps,
)
ORDER = {"error": 0, "warning": 1, "info": 2}


def review(netlist: Netlist, pads: Optional[Dict[str, Set[str]]] = None) -> List[Finding]:
    """Every finding, the most serious first."""
    circuit = Circuit(netlist)
    out: List[Finding] = []
    for check in CHECKS:
        out += check(circuit)
    if pads:
        out += _footprints(circuit, pads)
    return sorted(out, key=lambda f: (ORDER[f.severity], f.rule, f.at))


def ignored(finding: Finding, patterns: Iterable[str]) -> bool:
    """Whether an ignore list covers a finding, by id, by rule, or with ``*``."""
    for pattern in patterns:
        if pattern in (finding.id, finding.rule):
            return True
        if "*" in pattern:
            expr = ".*".join(re.escape(part) for part in pattern.split("*"))
            if re.fullmatch(expr, finding.id):
                return True
    return False


def as_dict(finding: Finding) -> Dict[str, Any]:
    return {
        "id": finding.id,
        "severity": finding.severity,
        "message": finding.message,
        "fix": finding.fix,
        "parts": list(finding.parts),
        "nets": list(finding.nets),
    }


__all__ = ["Circuit", "Finding", "as_dict", "farads", "ignored", "ohms", "rail_volts", "review"]
