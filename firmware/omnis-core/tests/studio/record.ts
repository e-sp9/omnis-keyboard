// Writes the three files beside this one: what Studio's own code asks, what
// its stand-in for a keyboard answers, and what each word is to type.
//
// Copy this into `packages/core/src` of a copy of e-sp9/omnis-studio, with its
// packages installed, and run `bun record.ts` there.
import { FakeKeyboard } from "./fake-keyboard";
import { Keyboard, Talk, VIAL, OMNIS, vialMarker, sideMarker, type HidPort } from "./hid";
import {
  actions,
  defaults,
  face,
  label,
  settingsSchema,
  type Binding,
  type Mode,
  type Settings,
} from "./settings";
import {
  chordKeys,
  hidUsage,
  macroAction,
  onceTargets,
  parseChord,
  unshifted,
  modifiersOf,
  type Mod,
} from "./actions";
import { keycode } from "./vial";
import { liveReport, services, type Info } from "./custom";
import { everything } from "./everything";
const out: string[] = [];
const hex = (d: Uint8Array) => {
  let n = d.length;
  while (n > 1 && d[n - 1] === 0) n--;
  return [...d.subarray(0, n)].map((b) => b.toString(16).padStart(2, "0")).join("");
};

// As the first settings of the firmware: Studio's, and the 30 minutes of sleep
// it always had.
const first = () => {
  const s = defaults();
  s.power.sleepMin = 30;
  return s;
};
const fake = new FakeKeyboard(first());
fake.permitted = true;
const [vial, side] = (await fake.hid.getDevices()) as HidPort[];
function tap(port: HidPort, name: string): HidPort {
  let asked: Uint8Array | null = null;
  port.addEventListener("inputreport", (e) => {
    const r = new Uint8Array(e.data.buffer, e.data.byteOffset, 32).slice();
    const q = asked!;
    asked = null;
    // RMK 0.9.0 says so of an entry that it has stored. Studio does not look.
    if (name === "v" && q[0] === 0xfe && q[1] === 0x0d && (q[2] === 2 || q[2] === 4)) r[0] = 0;
    out.push(`${name} ${hex(q)} ${hex(q) === hex(r) ? "=" : hex(r)}`);
  });
  const send = port.sendReport.bind(port);
  port.sendReport = async (id, d) => {
    asked = d.slice();
    return send.call(port, id, d);
  };
  return port;
}
const talks = [
  new Talk(tap(vial, "v"), VIAL, vialMarker),
  new Talk(tap(side, "o"), OMNIS, sideMarker),
] as const;
for (const t of talks) await t.open();
const k = new Keyboard(...talks);

// Every key of every layer has something else, of every kind there is.
export function full(mode: Mode): Settings {
  const s = everything();
  s.mode = mode;
  const mods = ["", "Shift", "Ctrl", "Alt", "Primary", "Primary+Shift", "Ctrl+Alt", "Alt+Shift"];
  const plain = chordKeys.filter((x) => !["Kana", "Eisu", "Henkan", "Muhenkan"].includes(x));
  const words = [
    "Kana",
    "Eisu",
    "Henkan",
    "Muhenkan",
    "Lang",
    "Toggle",
    "CapsWord",
    "Repeat",
    "Left",
    "Right",
    "Middle",
    "Profile",
    "Link",
    "Mac",
    "Windows",
    "Shift",
    "Ctrl",
    "Alt",
    "Primary",
    "Ctrl+Shift",
    "Primary+Alt",
    ...onceTargets.map((t) => `Once:${t}`),
    ...[0, 1, 5, 15].map(macroAction),
    "None",
  ];
  let n = 0;
  for (const [l, row] of s.layers.entries())
    for (const id of row.keys()) {
      const place = l * 40 + id;
      if (place % 4 === 1 && words.length) {
        row[id] = { tap: words.shift()!, hold: "None" };
        continue;
      }
      const m = mods[Math.floor(n / plain.length) + (l % 2)],
        key = plain[n++ % plain.length];
      row[id] = { tap: m ? `${m}+${key}` : key, hold: "None" };
    }
  // Tap and hold
  const holds = ["Numbers", "Symbols", "Nav", "Shift", "Ctrl", "Alt", "Primary", "Ctrl+Alt"];
  holds.forEach((hold, i) => (s.layers[i % 4][30 + i] = { tap: plain[i], hold }));
  // Eight kinds of multi-tap
  const multi: Binding[] = [
    { tap: "Toggle", hold: "PTT" },
    { tap: "Eisu", hold: "Shift", double: "Kana", again: "Once:Nav" },
    { tap: "Muhenkan", hold: "None", double: "Henkan" },
    { tap: "Primary+C", hold: "Primary+V" },
    { tap: "Macro:2", hold: "Macro:6", double: "Macro:16" },
    { tap: "None", hold: "Nav", double: "CapsWord" },
    { tap: "!", hold: "Once:Shift", again: "Repeat" },
    { tap: "Middle", hold: "Symbols", double: "Link", again: "↑" },
  ];
  multi.forEach((b, i) => (s.layers[i % 4][20 + ((2 * i) % 20)] = b));
  s.combos = [
    { layer: 0, keys: [13, 16], out: "Lang" },
    { layer: 0, keys: [2, 3, 4], out: "Esc" },
    { layer: 1, keys: [5, 6], out: "Primary+Shift+Z" },
    { layer: 2, keys: [10, 11, 12], out: "Macro:1" },
    { layer: 3, keys: [0, 9], out: "Muhenkan" },
    null,
    { layer: 1, keys: [8, 9], out: "Once:Symbols" },
    { layer: 0, keys: [7, 8], out: "Nav" },
  ];
  s.swaps = [
    { mod: "Shift", key: "Bksp", out: "Del" },
    { mod: "Primary", key: "H", out: "Alt+←" },
    { mod: "Ctrl", key: "Primary+A", out: "Kana" },
    null,
    { mod: "GUI", key: "Tab", out: "Ctrl+Tab" },
    { mod: "Alt", key: "1", out: "F1" },
    null,
    { mod: "Shift", key: "Lang", out: "Eisu" },
  ];
  // Twelve steps, the most there are, and the longest and the shortest wait
  s.macros[0] = {
    steps: [
      { press: "Primary+A" },
      { press: "Primary+C" },
      { wait: 5000 },
      { press: "Kana" },
      { press: "K" },
      { press: "Primary+Shift+4" },
      { wait: 10 },
      { press: "Eisu" },
      { press: "Ctrl+Alt+Del" },
      { press: "Lang" },
      { press: "!" },
      { press: "Enter" },
    ],
  };
  s.macros[1] = {
    steps: [
      { press: "Muhenkan" },
      { wait: 254 },
      { press: "Henkan" },
      { wait: 255 },
      { press: "Shift" },
    ],
  };
  s.macros[5] = { steps: [{ press: "Primary" }] };
  s.macros[15] = {
    steps: Array.from({ length: 12 }, (_, i) => ({ press: "Primary+" + ((i + 1) % 10) })),
  };
  s.dial = { normal: "音量", shift: "縦スクロール", nav: "横スクロール" };
  s.pointer = {
    ...s.pointer,
    ...face({ angle: mode === "Mac" ? -17 : 45, swap: true, invert_x: true, invert_y: false }),
    gain: mode === "Mac" ? 3000 : 100,
    autoClickMs: mode === "Mac" ? 2000 : 0,
  };
  s.drum = { reverse: true, inertia: true, flickMs: 80, glideMs: 1600 };
  s.scroll = { step: 256, invert_x: true, invert_y: false };
  s.power = { battery: mode === "Mac" ? "直線" : "アルカリ", sleepMin: mode === "Mac" ? 60 : 5 };
  s.feel = { holdMs: 500, comboMs: 120, guard: mode === "Mac" ? "強め" : "標準" };
  return settingsSchema.parse(s);
}
let hint: Settings | undefined;
async function step(name: string, job: () => Promise<unknown>) {
  out.push(`# ${name}`);
  await job();
}
const status = (over: Partial<Info>) => Object.assign(fake.info, over);
await step("hello", async () => {
  if (!(await k.greets())) throw 1;
  await k.info();
});
let held = await (async () => {
  out.push("# load: as it comes");
  return k.load(first());
})();
if (!Bun.deepEquals(held.settings, first())) throw Error("first");
const all: [string, Settings][] = [
  ["everything", everything()],
  ["full Mac", full("Mac")],
  ["full Windows", full("Windows")],
  ["back", first()],
];
for (const [name, s] of all) {
  await step(`save: ${name}`, () => k.save(held, s));
  out.push(`# load: ${name}`);
  held = await k.load(s);
  if (!Bun.deepEquals(held.settings, s)) {
    for (const key of Object.keys(s) as (keyof Settings)[])
      if (!Bun.deepEquals(s[key], held.settings[key]))
        console.log(name, key, JSON.stringify(s[key]), JSON.stringify(held.settings[key]));
    throw Error(name);
  }
}
await step("orders", async () => {
  await k.watch();
  for (const what of [1, 2, 3])
    for (const slot of [0, 1, 2]) await k.order(services.profile, [what, slot]);
  await k.order(services.watch, [0]);
});
await Bun.write("sessions.txt", out.join("\n") + "\n");

// Words: both codes, then the modifiers and the key that each is to send
const bit: Record<Mod, (m: Mode) => number> = {
  Ctrl: () => 1,
  Shift: () => 2,
  Alt: () => 4,
  GUI: () => 8,
  Primary: (m) => (m === "Mac" ? 8 : 1),
};
const sum = (mods: Mod[], mode: Mode) => mods.reduce((n, m) => n | bit[m](mode), 0);
const mouse: Record<string, number> = { Left: 0xd1, Right: 0xd2, Middle: 0xd3 };
function strokes(word: string, mode: Mode): string {
  const text = label(word, mode)
    .replace("Option", "Alt")
    .replace("Win+", "GUI+")
    .replace("Cmd+", "GUI+");
  const two = (mods: number, key: number) =>
    mods.toString(16).padStart(2, "0") + key.toString(16).padStart(2, "0");
  if (mouse[word]) return two(0, mouse[word]);
  if (Object.hasOwn(hidUsage, text)) return two(0, hidUsage[text]);
  if (Object.hasOwn(unshifted, text)) return two(2, hidUsage[unshifted[text]]);
  const c = parseChord(text);
  if (c?.key) return two(sum(c.mods, mode), hidUsage[c.key]);
  const mods = sum(modifiersOf(text), mode);
  if (!mods) throw Error(word);
  return two(mods, 0);
}
const special = new Set([
  "None",
  "Nav",
  "Numbers",
  "Symbols",
  "CapsWord",
  "Repeat",
  "Profile",
  "Link",
  "Mac",
  "Windows",
]);
const chords = [
  "Primary",
  "Ctrl",
  "Alt",
  "Shift",
  "GUI",
  "Primary+Shift",
  "Ctrl+Alt",
  "Ctrl+Alt+Shift",
  "Alt+Shift",
  "Primary+Alt+Shift",
];
const list = [
  ...new Set([
    ...actions.filter((a) => !special.has(a)),
    ...chordKeys,
    ...chords,
    ...chords.flatMap((m) => ["A", "4", "←", "Kana", "Space", "F12"].map((x) => `${m}+${x}`)),
  ]),
];
const h4 = (n: number) => n.toString(16).padStart(4, "0");
await Bun.write(
  "words.txt",
  list
    .map((w) =>
      [...(["Mac", "Windows"] as const).flatMap((m) => [h4(keycode(w, m)), strokes(w, m)]), w].join(
        " ",
      ),
    )
    .join("\n") + "\n",
);
// What is pressed
const live = Array.from({ length: 40 }, (_, id) => ({ layer: id % 4, down: [id] })).concat([
  { layer: 3, down: [0, 8, 15, 16, 31, 32, 39] },
  { layer: 0, down: [] },
]);
await Bun.write(
  "live.txt",
  live.map((l) => `${l.layer} ${l.down.join(",") || "-"} ${hex(liveReport(l))}`).join("\n") + "\n",
);
console.log(out.length, list.length);
