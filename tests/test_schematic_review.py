"""Tests for utils.schematic_review: each rule on a circuit with and without the mistake."""

import sys
from pathlib import Path
from unittest.mock import patch

import pytest

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))

from utils.kicad_netlist import Netlist, parse_netlist  # noqa: E402
from utils.schematic_review import (  # noqa: E402
    farads,
    ignored,
    ohms,
    rail_volts,
    rated_volts,
    review,
)

pytestmark = pytest.mark.unit


def circuit(parts, nets, dnp=(), files=None):
    """parts: {ref: value}; nets: {name: "U1.3:VDD R1.2 ..."}; a type may follow: U1.3:VDD:power_in"""
    out = Netlist()
    for ref, value in parts.items():
        out.components.append(
            {
                "reference": ref,
                "value": value,
                "description": "Light emitting diode" if value == "LED" else "",
                "fields": {},
                "dnp": ref in dnp,
                "sheetname": (files or {}).get(ref, ("", ""))[0],
                "sheetfile": (files or {}).get(ref, ("", ""))[1],
            }
        )
    for net, pins in nets.items():
        out.net_names.append(net)
        for pin in pins.split():
            name = pin.split(":")
            ref, number = name[0].split(".")
            out.pad_nets[(ref, number)] = net
            out.pins[(ref, number)] = (
                name[1] if len(name) > 1 else "",
                name[2] if len(name) > 2 else "passive",
            )
    return out


def found(parts, nets, rule, **more):
    return [f for f in review(circuit(parts, nets, **more)) if f.rule == rule]


@pytest.mark.parametrize(
    "text, value",
    [("5.1K", 5100), ("4K7", 4700), ("0R", 0), ("330R", 330), ("10k/1%", 1e4), ("1M", 1e6),
     ("5K1", 5100), ("2R2", 2.2), ("10m", 0.01), ("LED", None)],  # fmt: skip
)
def test_ohms(text, value):
    assert ohms(text) == (None if value is None else pytest.approx(value))


def test_other_values():
    assert farads("10uF/25V") == pytest.approx(1e-5) and farads("4n7") == pytest.approx(4.7e-9)
    assert farads("NC") is None
    assert rated_volts("10uF/25V") == 25 and rated_volts("100nF") is None
    assert [rail_volts(n) for n in ("P3V3", "+5V", "/PWR/12V", "VBUS", "VBAT", "SYS")] == [
        3.3,
        5.0,
        12.0,
        5.0,
        4.2,
        None,
    ]


MIC = {"U5": "MIC", "C1": "1uF", "C2": "100nF"}


def test_swapped_supply_pin():
    """The microphone whose VDD and OUT were numbered the wrong way round."""
    bad = found(
        MIC,
        {
            "P3V3": "U5.2:OUT C2.1",
            "/Audio/MIC": "U5.1:VDD C1.1",
            "GND": "U5.3:GND C2.2",
            "X": "C1.2",
        },
        "supply_pin",
    )
    assert [f.at for f in bad] == ["U5.1"] and bad[0].severity == "error"
    assert "U5.2 (OUT) is on the supply P3V3" in bad[0].message and "swapped" in bad[0].fix
    good = {
        "P3V3": "U5.1:VDD C2.1",
        "/Audio/MIC": "U5.2:OUT C1.1",
        "GND": "U5.3:GND C2.2",
        "X": "C1.2",
    }
    assert not found(MIC, good, "supply_pin")


def test_a_filtered_supply_is_a_supply():
    parts = {"U1": "ESP32-S3", "L2": "2nH", "C3": "100nF"}
    nets = {"P3V3": "L2.1", "Net-(C3-Pad1)": "L2.2 C3.1 U1.2:VDD3P3", "GND": "C3.2 U1.57:GND"}
    assert not found(parts, nets, "supply_pin") and not found(parts, nets, "decoupling")


def test_ground_pin_on_a_signal():
    parts = {"U1": "X", "R1": "0R"}
    assert found(parts, {"SIG": "U1.1:GND", "GND": "R1.1"}, "ground_pin")
    assert not found(parts, {"Net-(R1-Pad2)": "U1.1:GND R1.2", "GND": "R1.1"}, "ground_pin")


def test_a_local_label_on_two_sheets():
    """I2C0_SDA drawn with a local label on the power sheet never reached the bus."""
    parts = {"U1": "MCU", "U8": "PMIC", "R1": "10K"}
    nets = {"I2C0_SDA": "U1.1:GPIO17 R1.2", "/Power/I2C0_SDA": "U8.39:SDA", "P3V3": "R1.1 U1.2"}
    bad = found(parts, nets, "label_not_joined")
    assert [(f.severity, f.parts) for f in bad] == [("error", ("U8",))]
    assert not found(parts, nets, "single_pin_net")  # told once, not twice


def test_a_sheet_used_twice_has_its_own_nets():
    parts = {"U1": "A", "U2": "A", "R1": "1k", "R2": "1k"}
    files = {"U1": ("amp1", "amp.kicad_sch"), "U2": ("amp2", "amp.kicad_sch")}
    nets = {"/amp1/IN": "U1.1 R1.1", "/amp2/IN": "U2.1 R2.1"}
    assert not found(parts, nets, "label_not_joined", files=files)


def test_names():
    nets = {"UART_TX": "U1.1 R1.1", "UARTTX": "U2.1 R2.1", "+12V": "R1.2", "-12V": "R2.2"}
    parts = {"U1": "A", "U2": "B", "R1": "1k", "R2": "1k"}
    assert [f.at for f in found(parts, nets, "similar_names")] == ["UARTTX"]


def test_decoupling():
    parts = {"U1": "A", "U2": "B", "C1": "100nF"}
    nets = {"P3V3": "U1.1:VDD", "GND": "U1.2:GND"}
    assert found(parts, nets, "decoupling")
    nets = {"P3V3": "U1.1:VDD U2.1:VDD C1.1", "GND": "U1.2:GND U2.2:GND C1.2"}
    assert not found(parts, nets, "decoupling") and found(parts, nets, "few_capacitors")


def test_i2c_pullups():
    parts = {"U1": "A", "U2": "B", "R1": "10K", "R2": "10K", "R3": "100R"}
    chips = "U1.1:SDA U2.1:SDA"
    assert found(parts, {"SDA": chips, "P3V3": "R1.1"}, "i2c_pullup")[0].severity == "error"
    assert not found(parts, {"SDA": chips + " R1.2", "P3V3": "R1.1"}, "i2c_pullup")
    double = found(parts, {"SDA": chips + " R1.2 R2.2", "P3V3": "R1.1 R2.1"}, "i2c_pullup")
    assert double[0].severity == "info" and "5 kohm" in double[0].message
    strong = found(parts, {"SDA": chips + " R3.2", "P3V3": "R3.1"}, "i2c_pullup")
    assert strong[0].severity == "warning"
    rails = {"SDA": chips + " R1.2 R2.2", "P3V3": "R1.1", "P5V0": "R2.1"}
    assert found(parts, rails, "i2c_two_rails")


def test_a_part_that_is_not_fitted_does_not_count():
    parts = {"U1": "A", "U2": "B", "R1": "10K"}
    nets = {"SDA": "U1.1:SDA U2.1:SDA R1.2", "P3V3": "R1.1"}
    assert found(parts, nets, "i2c_pullup", dnp=("R1",))


def test_reset_of_an_esp32():
    parts = {"U1": "ESP32-S3R8", "R1": "10K", "C1": "1uF", "C2": "10nF", "S1": "KEY"}
    assert (
        found(parts, {"RST": "U1.4:CHIP_PU S1.1", "P3V3": "R1.1"}, "floating_input")[0].severity
        == "error"
    )
    nets = {"RST": "U1.4:CHIP_PU R1.2 {}", "P3V3": "R1.1", "GND": "C1.2 C2.2"}

    def with_cap(pin):
        return {**nets, "RST": nets["RST"].format(pin)}

    assert not found(parts, with_cap("C1.1"), "reset_rc")
    assert found(parts, with_cap("C2.1"), "reset_rc") and found(parts, with_cap(""), "reset_rc")


def test_crystal_load():
    parts = {"U1": "A", "Y1": "40MHz", "C13": "22pF", "C14": "22pF", "L3": "24nH"}
    nets = {
        "A": "U1.1 L3.2",
        "B": "L3.1 Y1.1 C13.1",
        "C": "U1.2 Y1.3 C14.1",
        "GND": "C13.2 C14.2 Y1.2",
    }
    note = found(parts, nets, "crystal_load")
    assert [f.severity for f in note] == ["info"] and "14 pF" in note[0].message
    nets["C"] = "U1.2 Y1.3"
    assert found(parts, nets, "crystal_load")[0].severity == "warning"


def test_usb_c():
    parts = {"P4": "TYPE-C", "R1": "5K1", "R2": "5K1", "R3": "10K"}
    good = {"A": "P4.A5:CC1 R1.1", "B": "P4.B5:CC2 R2.1", "GND": "R1.2 R2.2"}
    assert not found(parts, good, "usb_cc")
    assert len(found(parts, {"A": "P4.A5:CC1", "B": "P4.B5:CC2"}, "usb_cc")) == 2
    shared = {"A": "P4.A5:CC1 P4.B5:CC2 R1.1", "GND": "R1.2"}
    assert found(parts, shared, "usb_cc")[0].severity == "error"
    wrong = {"A": "P4.A5:CC1 R3.1", "B": "P4.B5:CC2 R2.1", "GND": "R3.2 R2.2"}
    assert found(parts, wrong, "usb_cc")[0].severity == "warning"


def test_uart():
    parts = {"U1": "A", "M1": "GPS"}
    assert found(parts, {"TX": "U1.1:TXD M1.2:TXD0"}, "uart_direction")
    assert not found(parts, {"TX": "U1.1:TXD M1.3:RXD0"}, "uart_direction")
    assert not found(parts, {"TX": "U1.1:U0TXD/GPIO43 M1.2:TXD0"}, "uart_direction")


def test_led_and_gate():
    parts = {"D1": "LED", "R1": "330R", "U1": "A", "Q1": "AO3400", "R2": "100K"}
    assert found(parts, {"P3V3": "D1.A", "X": "D1.K U1.1"}, "led_resistor")
    assert not found(parts, {"P3V3": "R1.1", "Y": "R1.2 D1.A", "X": "D1.K U1.1"}, "led_resistor")
    assert not found(parts, {"P3V3": "D1.A", "X": "D1.K U1.1:CHGLED"}, "led_resistor")
    assert found(parts, {"G": "Q1.1:G U1.2"}, "floating_gate")
    assert not found(parts, {"G": "Q1.1:G U1.2 R2.1", "GND": "R2.2"}, "floating_gate")


def test_capacitor_voltage():
    parts = {"C1": "10uF/6.3V", "C2": "10uF/25V", "C3": "100nF/6.3V", "U1": "A"}
    nets = {"P5V0": "C1.1 C2.1 C3.1", "GND": "C1.2 C2.2 C3.2"}
    assert [(f.at, f.severity) for f in found(parts, nets, "capacitor_voltage")] == [
        ("C1", "warning")
    ]
    nets = {"P12V0": "C1.1 C2.1", "GND": "C1.2 C2.2"}
    assert [(f.at, f.severity) for f in found(parts, nets, "capacitor_voltage")] == [
        ("C1", "error")
    ]


def test_strapping_pins():
    parts = {"U1": "ESP32-S3R8", "R1": "10K", "R2": "10K"}
    nets = {"LED": "U1.51:GPIO45 R1.1", "BOOT": "U1.5:GPIO0 R2.1", "P3V3": "R1.2 R2.2"}
    assert [f.at for f in found(parts, nets, "strapping_pin")] == ["U1.51"]
    parts["U1"] = "ESP32-WROOM-32"
    assert not found(parts, nets, "strapping_pin")  # GPIO45 means nothing there
    nets["LED"] = "U1.14:MTDI/GPIO12 R1.1"
    assert [f.at for f in found(parts, nets, "strapping_pin")] == ["U1.14"]


def test_shorted_part_and_missing_pad():
    netlist = circuit({"R1": "1k", "U1": "A"}, {"N": "R1.1 R1.2 U1.9"})
    rules = {f.rule for f in review(netlist, {"U1": {"1", "2"}, "R1": {"1", "2"}})}
    assert {"shorted_part", "pin_without_pad"} <= rules


def test_ignore_list():
    finding = found({"U1": "A"}, {"SIG": "U1.1:VDD"}, "supply_pin")[0]
    assert finding.id == "supply_pin:U1.1"
    for pattern in ("supply_pin:U1.1", "supply_pin", "supply_pin:U1*"):
        assert ignored(finding, [pattern])
    assert not ignored(finding, ["supply_pin:U2*", "decoupling"])


NETLIST = """(export (version "E") (design (sheet (number "1") (name "/")))
 (components
  (comp (ref "U5") (value "MIC") (footprint "x:y") (description "Microphone")
   (sheetpath (names "/") (tstamps "/")) (tstamps "a"))
  (comp (ref "C2") (value "100nF") (footprint "x:c") (sheetpath (names "/") (tstamps "/")) (tstamps "b")))
 (nets
  (net (code "1") (name "P3V3") (node (ref "U5") (pin "2") (pinfunction "OUT_2") (pintype "passive"))
   (node (ref "C2") (pin "1") (pintype "passive")))
  (net (code "2") (name "/MIC") (node (ref "U5") (pin "1") (pinfunction "VDD") (pintype "power_in")))))
"""


def test_pin_names_come_from_the_netlist():
    """KiCad 10 writes OUT_2 for pin 2 named OUT; KiCad 9 writes OUT."""
    netlist = parse_netlist(NETLIST)
    assert netlist.pins[("U5", "2")] == ("OUT", "passive")
    assert netlist.pins[("U5", "1")] == ("VDD", "power_in")
    assert netlist.components[0]["description"] == "Microphone"


def test_the_command(tmp_path):
    from commands import schematic_review as command

    for name in ("top.kicad_pro", "top.kicad_sch", "audio.kicad_sch"):
        (tmp_path / name).write_text("{}", encoding="utf-8")
    sheet, top = str(tmp_path / "audio.kicad_sch"), str(tmp_path / "top.kicad_sch")
    with (
        patch.object(command, "resolve_kicad_cli", return_value="kicad-cli"),
        patch.object(command, "export_netlist", return_value=parse_netlist(NETLIST)) as export,
    ):
        reply = command.review_schematic(None, None, {"schematicPath": sheet})
        assert export.call_args.args[1] == top and reply["schematicPath"] == top
        assert reply["summary"]["error"] == 1 and "supply_pin:U5.1" in str(reply["findings"])
        (tmp_path / "top.layout-rules.json").write_text(
            '{"review": {"ignore": ["supply_pin:U5.1"]}}', encoding="utf-8"
        )
        reply = command.review_schematic(
            None, str(tmp_path / "top.kicad_pcb"), {"severity": "error"}
        )
        assert reply["findings"] == [] and any("accepted" in n for n in reply["notes"])
        assert not command.review_schematic(None, None, {"schematicPath": "/no/such.kicad_sch"})[
            "success"
        ]
