/**
 * Whole-layout tools: the built-in router, the chain that follows placement,
 * the per-project layout rules, impedance checks, and the schematic review.
 */

import { McpServer } from "@modelcontextprotocol/sdk/server/mcp.js";
import { z } from "zod";

const positive = () => z.number().positive();

const pairRule = z.object({
  name: z.string().optional(),
  positive: z.string(),
  negative: z.string(),
  impedance: positive().optional().describe("Differential impedance in ohms, e.g. 90 for USB"),
  tolerance: positive().optional().describe("Percent (default 10)"),
  maxSkew: positive().optional().describe("Largest length difference in mm"),
  frequencyGHz: positive().optional(),
  width: positive().optional().describe("Default width for route_differential_pair, in mm"),
  gap: positive().optional().describe("Default gap for route_differential_pair, in mm"),
});

const layoutRules = z
  .object({
    placement: z
      .object({
        fixed: z.array(z.string()).nullable().optional().describe("Parts no command may move"),
        spacing: z.number().min(0).nullable().optional().describe("Courtyard to courtyard, mm"),
        grid: positive().nullable().optional().describe("Placement grid, mm"),
        edgeClearance: z.number().min(0).nullable().optional(),
        maxMove: positive().nullable().optional(),
        rotate: z.boolean().nullable().optional(),
      })
      .strict()
      .nullable()
      .optional(),
    routing: z
      .object({
        widths: z
          .record(z.string(), positive().nullable())
          .nullable()
          .optional()
          .describe('Width in mm by net name or pattern: {"VBAT": 0.5, "P3V3*": 0.3}'),
        neckWidth: positive().nullable().optional().describe("Narrowest width at small pads, mm"),
        clearance: positive().nullable().optional(),
        viaDiameter: positive().nullable().optional(),
        viaDrill: positive().nullable().optional(),
        first: z.array(z.string()).nullable().optional().describe("Critical nets, routed first"),
        keep: z
          .array(z.string())
          .nullable()
          .optional()
          .describe("Nets whose tracks stay exactly as they are"),
      })
      .strict()
      .nullable()
      .optional(),
    cleanup: z
      .object({
        minLength: positive().nullable().optional(),
        cutCorners: z.boolean().nullable().optional(),
        moveVias: z.boolean().nullable().optional(),
      })
      .strict()
      .nullable()
      .optional(),
    stitching: z
      .object({
        net: z.string().nullable().optional(),
        spacing: positive().nullable().optional(),
        viaDiameter: positive().nullable().optional(),
        viaDrill: positive().nullable().optional(),
        clearance: positive().nullable().optional(),
      })
      .strict()
      .nullable()
      .optional(),
    review: z
      .object({ ignore: z.array(z.string()).nullable().optional() })
      .strict()
      .nullable()
      .optional()
      .describe("ignore: review_schematic findings that were accepted, by id, rule or pattern"),
    pairs: z.array(pairRule.strict()).nullable().optional().describe("Differential pairs"),
    impedance: z
      .array(
        z
          .object({
            nets: z.array(z.string()),
            impedance: positive(),
            tolerance: positive().optional(),
            frequencyGHz: positive().optional(),
          })
          .strict(),
      )
      .nullable()
      .optional()
      .describe("Single-ended nets with a target, e.g. 50 ohm antenna tracks"),
    notes: z.any().optional(),
  })
  .strict();

export function registerLayoutTools(server: McpServer, callKicadScript: Function) {
  const text = (result: unknown) => ({
    content: [{ type: "text" as const, text: JSON.stringify(result, null, 2) }],
  });

  server.tool(
    "route_board",
    "Route every net that is not connected yet with the built-in router (needs a C compiler such as gcc, no Java). Keeps the tracks that are there, uses 45-degree turns, narrows wide tracks at small pads, puts thermal vias in ground pads under ICs, leaves planes alone, and checks every new track against the board before adding it. Takes widths, via size, critical nets and nets to keep from the layout rules file (get_layout_rules). Usually follow it with cleanup_short_tracks, refill_zones and run_drc, or use finish_layout, which does all of that. Use dryRun to preview.",
    {
      boardPath: z.string().optional().describe("Board file (default: the loaded board)"),
      nets: z
        .array(z.string())
        .optional()
        .describe("Only these nets; names or patterns with * (default: every net)"),
      excludeNets: z.array(z.string()).optional().describe("Nets to leave unrouted"),
      first: z
        .array(z.string())
        .optional()
        .describe("Critical nets (antenna, crystal, USB, switcher): the others make way for them"),
      widths: z
        .record(z.string(), positive())
        .optional()
        .describe("Track width in mm by net name or pattern (default: the net class)"),
      neckWidth: positive()
        .optional()
        .describe("Narrowest width near small pads, mm (default: the board minimum)"),
      clearance: positive().optional().describe("Keep at least this clearance, mm"),
      viaDiameter: positive().optional().describe("mm (default: the Default net class)"),
      viaDrill: positive().optional().describe("mm (default: the Default net class)"),
      grid: positive().optional().describe("Routing grid in mm (default 0.05, coarser if large)"),
      thermalVias: z
        .boolean()
        .optional()
        .describe("Put vias into ground pads under ICs (default true)"),
      removeTracks: z
        .boolean()
        .optional()
        .describe("Delete the unlocked tracks of these nets first (default false)"),
      timeLimit: positive().optional().describe("Seconds to search (default 240)"),
      dryRun: z.boolean().optional().describe("Report without changing the board"),
    },
    async (args: any) => text(await callKicadScript("route_board", args)),
  );

  server.tool(
    "finish_layout",
    "Everything that follows placement, in one call: DRC before, route the open nets, clean up short tracks and square corners, pour the zones, add ground stitching vias, pour again, DRC after, and a report that compares both. Saves the board after each step and keeps a copy of it from before. Uses the layout rules file. Takes minutes: if the connection times out, the work goes on; call again with lastReport=true to read the result. Close the board in KiCad first.",
    {
      boardPath: z.string().optional().describe("Board file (default: the loaded board)"),
      skip: z
        .array(z.enum(["route", "cleanup", "stitching", "drc"]))
        .optional()
        .describe("Steps to leave out"),
      router: z
        .enum(["auto", "builtin", "freerouting"])
        .optional()
        .describe("auto uses the built-in router, and Freerouting when no C compiler is there"),
      nets: z.array(z.string()).optional().describe("Route only these nets"),
      removeTracks: z
        .boolean()
        .optional()
        .describe("Delete unlocked tracks and route again from nothing (default false)"),
      timeLimit: positive().optional().describe("Seconds for routing (default 240)"),
      dryRun: z.boolean().optional().describe("Try the routing without changing the board"),
      lastReport: z.boolean().optional().describe("Only return the report of the last run"),
    },
    async (args: any) => text(await callKicadScript("finish_layout", args)),
  );

  server.tool(
    "get_layout_rules",
    "Read the project's layout rules: fixed parts, spacing and grid, track widths, via size, critical nets, nets to keep, differential pairs, impedance targets. They are stored in <board>.layout-rules.json next to the board and are the defaults of every placement, routing, cleanup and check command. Read them before laying out a board.",
    {},
    async (args: any) => text(await callKicadScript("get_layout_rules", args)),
  );

  server.tool(
    "set_layout_rules",
    "Change the project's layout rules. The given rules are merged into the file; null removes a key; a list replaces the old list. Afterwards commands refuse to move fixed parts or change kept nets, and use the widths, via size and spacing as defaults. Record what the user decides about a layout here, so it holds in later sessions.",
    {
      rules: layoutRules,
      replace: z
        .boolean()
        .optional()
        .describe("Write these rules as the whole file instead of merging (default false)"),
      dryRun: z.boolean().optional().describe("Check the rules without writing the file"),
    },
    async (args: any) => text(await callKicadScript("set_layout_rules", args)),
  );

  server.tool(
    "calculate_impedance",
    "Impedance of a track width, or the width for a target impedance, on this board's stackup. Covers outer layers (microstrip, with ground copper beside the track if groundGap is given), inner layers (stripline), and differential pairs (gap). Solved from the cross-section, not from approximate formulas.",
    {
      layer: z.string().optional().describe("Copper layer (default F.Cu)"),
      width: positive().optional().describe("Track width in mm: gives its impedance"),
      target: positive().optional().describe("Ohms: gives the width. Differential with gap"),
      gap: positive().optional().describe("Gap between the two tracks of a pair, mm"),
      groundGap: positive()
        .optional()
        .describe("Distance to the ground pour beside the track on the same layer, mm"),
      heightMm: positive().optional().describe("Dielectric to the plane (default: the stackup)"),
      epsilonR: positive().optional().describe("Default: the stackup"),
      copperMm: positive().optional().describe("Copper thickness (default: the stackup)"),
      heightAboveMm: positive().optional().describe("Inner layers: dielectric to the second plane"),
    },
    async (args: any) => text(await callKicadScript("calculate_impedance", args)),
  );

  server.tool(
    "check_impedance",
    "Check the tracks on the board: for differential pairs the length of each side from part to part, skew, vias, how much of the way they run side by side, gap and differential impedance; for single nets the impedance of each width. Measures the ground copper beside and under the track, and names where the plane is missing. Without nets and pairs it checks what the layout rules file lists, or else every pair it recognises by name. Run refill_zones first.",
    {
      nets: z.array(z.string()).optional().describe("Single-ended nets, names or patterns"),
      pairs: z
        .array(pairRule.omit({ width: true }))
        .optional()
        .describe("Differential pairs"),
      impedance: positive().optional().describe("Target in ohms for nets and pairs without one"),
      tolerance: positive().optional().describe("Percent (default 10)"),
      maxSkew: positive().optional().describe("Largest length difference in mm"),
      frequencyGHz: positive()
        .optional()
        .describe("Adds each length in wavelengths; a mismatch matters little below 0.05"),
    },
    async (args: any) => text(await callKicadScript("check_impedance", args)),
  );

  server.tool(
    "review_schematic",
    "Review a whole schematic for common design mistakes that ERC does not see: supply or ground pins on the wrong net, swapped pins, the same label on sheets that are not joined, missing decoupling, I2C pull-ups missing or doubled, floating reset, enable and gate pins, reset RC, crystal load capacitors, USB-C CC resistors, TX to TX, LEDs without resistors, capacitor voltage ratings, ESP32 strapping pins, and symbol pins without a pad in the footprint. Reads the netlist and changes nothing. Each finding has an id; accepted ones go into ignore, or review.ignore in the layout rules. Run run_erc as well.",
    {
      schematicPath: z
        .string()
        .optional()
        .describe("Any sheet of the project (default: the schematic of the loaded board)"),
      severity: z
        .enum(["error", "warning", "info"])
        .optional()
        .describe("Show findings from this severity up (default info: all)"),
      ignore: z
        .array(z.string())
        .optional()
        .describe('Finding ids, rule names or patterns to hide, e.g. "crystal_load:*"'),
    },
    async (args: any) => text(await callKicadScript("review_schematic", args)),
  );
}
