# Layout Guide

From a schematic to a checked board, with the tools that work on the whole board at once.

```text
review_schematic -> sync_schematic_to_board -> set_layout_rules -> placement
                 -> finish_layout -> check_impedance -> look at it in KiCad
```

All of these edit or read the files on disk. Close the board in KiCad before a tool changes it, and
reopen it (File > Revert) afterwards.

## Review the schematic

`review_schematic` exports the netlist with `kicad-cli` and looks for mistakes that ERC does not see,
because most library symbols leave their pins passive.

| Rule                                       | What it finds                                                                       |
| ------------------------------------------ | ----------------------------------------------------------------------------------- |
| `supply_pin`, `ground_pin`                 | VDD, VCC, GND and similar pins that no supply or ground reaches, and swapped pins   |
| `label_not_joined`                         | The same label on several sheets that are separate nets                             |
| `single_pin_net`, `similar_names`          | Nets that end in one pin, labels that differ only in spelling                       |
| `decoupling`, `few_capacitors`             | Supplies of a chip without a capacitor to ground, or with fewer than it feeds chips |
| `i2c_pullup`, `i2c_two_rails`              | Pull-ups that are missing, doubled, too strong, or on two supplies                  |
| `floating_input`, `floating_gate`          | Reset, enable and gate pins that nothing holds at a level                           |
| `reset_rc`, `strapping_pin`                | ESP32: the delay on EN, and resistors that change the boot mode                     |
| `crystal_load`, `usb_cc`, `uart_direction` | Load capacitors, USB-C CC resistors, TX wired to TX                                 |
| `led_resistor`, `capacitor_voltage`        | LEDs without a resistor, capacitors rated too low for their rail                    |
| `shorted_part`, `pin_without_pad`          | Parts with both pins on one net, symbol pins the footprint has no pad for           |

The checks go by names and values, so they can be wrong both ways. A finding that was looked at and
accepted goes into `review.ignore` of the layout rules by its id (`crystal_load:Y1`), its rule, or a
pattern (`decoupling:U3*`).

## Layout rules

`<board>.layout-rules.json` next to the board holds the decisions a layout is made by. Every
placement, routing, cleanup and check command takes its defaults from it; a value given in the call
wins. `set_layout_rules` merges into the file, and `null` removes a key. The file belongs in version
control with the board.

```json
{
  "version": 1,
  "placement": { "fixed": ["J1", "ANT1"], "spacing": 1.0, "grid": 0.1 },
  "routing": {
    "widths": { "VBAT": 0.5, "P3V3*": 0.3 },
    "neckWidth": 0.15,
    "viaDiameter": 0.5,
    "viaDrill": 0.3,
    "first": ["Net-(ANT1-FEED)", "USB_P", "USB_N"],
    "keep": ["Net-(ANT1-FEED)"]
  },
  "cleanup": { "minLength": 0.3 },
  "stitching": { "spacing": 5 },
  "pairs": [{ "positive": "USB_P", "negative": "USB_N", "impedance": 90, "maxSkew": 1 }],
  "impedance": [{ "nets": ["Net-(ANT1-FEED)"], "impedance": 50, "frequencyGHz": 2.45 }],
  "review": { "ignore": ["crystal_load:Y1"] }
}
```

- `placement.fixed`: commands that move, turn, replace or delete these parts are refused.
- `routing.keep`: the tracks of these nets are not routed over, cleaned up, changed or deleted, and
  `spread_components` leaves the parts on them where they are.
- Nets may be given in full (`/MCU/SDA`), by their last part (`SDA`), or with `*`.
- A file with a mistake stops the commands that depend on it and names the mistake.

Parts moved in the KiCad window are not held back by this file; lock them there.

## Route and finish

`route_board` routes what is not connected yet. Tracks that are there stay, so critical nets can be
routed by hand first. It needs a C compiler (`sudo apt install gcc` on Ubuntu) and compiles the
router on first use into `~/.kicad-mcp/bin`. Several attempts run side by side on as many processor
cores, and the first complete one is taken.

Tracks start and end at the centre of a pad. `route_board` routes to the centres, `route_trace` moves
a point that lies on a pad of its net to the centre, and `cleanup_short_tracks` does the same for
tracks that are already there (`padCenters: false` leaves them). Pads where other copper leaves no
room are listed in `offCenterPads`.

`finish_layout` runs the whole chain: DRC, `route_board`, `cleanup_short_tracks`, `refill_zones`,
`add_gnd_stitching_vias`, `refill_zones`, DRC. Its report compares the board before and after, and
names the copy of the board from before (`.mcp-backups/`). To go back, copy that file over the board.
When the client gives up waiting, the work goes on: `lastReport` returns the report later. It is also
written to `<board>.finish-report.json`.

Small and middle-sized boards take one to four minutes. A large board (300 nets on four layers) needs
a longer `timeLimit`; the reply says so when the search had too little time.

What the router does not do: match lengths, route a pair as a pair, or judge noise. Route antenna
tracks, switching supplies and fast pairs first, put them into `routing.keep`, and look at the result.

## Impedance and pairs

`calculate_impedance` gives the width for a target (`target: 50`), or the impedance of a width, from
the stackup in the board file. `groundGap` is the distance to a ground pour on the same layer, `gap`
the distance between the tracks of a pair.

`check_impedance` measures the routed tracks: length of both sides of a pair from part to part, skew,
vias, how much of the way they run together, the ground copper beside them, and how much of the
way a pour faces them on the next layer. A track without a plane has no defined impedance, whatever
its width.

The values come from solving the cross-section (method of moments, copper thickness included). They
agree within 0.2% with the exact solution for striplines and the usual formulas for microstrips. Not
included: solder mask, which lowers an outer track by about 1 to 3 ohms, and the tolerance of the
board itself, usually 10%.
