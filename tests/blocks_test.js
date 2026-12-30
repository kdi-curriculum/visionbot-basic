// Headless check of the VISION BOT blocks: loads Blockly (npm package) + languages + definition.js,
// builds every toolbox block, generates Python from a sample program that uses every block, and writes
// a runnable program for mpy-cross and the simulation (tests/sim_blocks.py).
//
//   npm i --prefix /dev/shm/vbot-node blockly@9            # once (OhStem uses the old Blockly.Python API)
//   NODE_PATH=/dev/shm/vbot-node/node_modules node tests/blocks_test.js [out.py]
//   VBOT_BLOCKLY=blockly12 ...                             # same check with another installed copy
//   VBOT_MPY_CROSS=/path/to/mpy-cross ...                  # default .venv/bin/mpy-cross of the repo
'use strict';
const fs = require('fs');
const path = require('path');
const vm = require('vm');
const { execFileSync } = require('child_process');

const ROOT = path.dirname(__dirname);
const OUT = process.argv[2] || '/dev/shm/vbot_blocks_program.py';
const MOD = process.env.VBOT_BLOCKLY || 'blockly';

let failed = 0;
function check(cond, msg) {
  if (cond) {
    console.log('PASS ' + msg);
  } else {
    failed++;
    console.log('FAIL ' + msg);
  }
}

const Blockly = require(MOD);
const py = require(MOD + '/python');
global.Blockly = Blockly;
Blockly.Python = py.pythonGenerator || py;   // Blockly 8 (the app runs 8.0.1) exports the generator itself
const version = Blockly.VERSION || JSON.parse(fs.readFileSync(path.join(path.dirname(require.resolve(MOD)), 'package.json'), 'utf8')).version;
console.log('Blockly ' + version);

function load(rel) {
  vm.runInThisContext(fs.readFileSync(path.join(ROOT, rel), 'utf8'), { filename: rel });
}

function textToDom(xml) {
  return (Blockly.utils.xml && Blockly.utils.xml.textToDom) ? Blockly.utils.xml.textToDom(xml) : Blockly.Xml.textToDom(xml);
}

// ---------------------------------------------------------------- files

check(execFileSync('python3', [path.join(ROOT, 'tools', 'build_icons.py'), '--check']).length === 0,
  'definition.js icon table matches images/*.svg');
const config = JSON.parse(fs.readFileSync(path.join(ROOT, 'config.json'), 'utf8'));
const missing = [].concat(config.libs, config.blocks, [config.toolbox, config.languages.vi, config.languages.en, config.poster])
  .filter((f) => !fs.existsSync(path.join(ROOT, f)));
check(missing.length === 0, 'config.json: every listed file exists ' + (missing.length ? missing.join(', ') : ''));

const msgKeys = (rel) => {
  const keys = new Set();
  const re = /Blockly\.Msg\.(VBOT_[A-Z_0-9]+)\s*=/g;
  let m;
  const src = fs.readFileSync(path.join(ROOT, rel), 'utf8');
  while ((m = re.exec(src))) keys.add(m[1]);
  return keys;
};
const vi = msgKeys('languages/vi.js');
const en = msgKeys('languages/en.js');
const used = new Set((fs.readFileSync(path.join(ROOT, 'definition.js'), 'utf8').match(/"VBOT_[A-Z_0-9]+"/g) || [])
  .map((s) => s.slice(1, -1)));
const notVi = [...used].filter((k) => !vi.has(k));
const notEn = [...used].filter((k) => !en.has(k));
check(notVi.length === 0 && notEn.length === 0, 'every text key used by definition.js is in vi.js and en.js ' +
  notVi.concat(notEn).join(', '));
check([...vi].every((k) => en.has(k)) && [...en].every((k) => vi.has(k)), 'vi.js and en.js have the same keys');

load('languages/vi.js');
load('definition.js');

// ---------------------------------------------------------------- toolbox

const toolbox = fs.readFileSync(path.join(ROOT, 'toolbox.xml'), 'utf8');
const types = [...toolbox.matchAll(/<block type="([a-z_0-9]+)"/g)].map((m) => m[1]);
const defined = Object.keys(Blockly.Blocks).filter((t) => t.startsWith('vbot_'));
// blocks with their own speed socket: out of the toolbox since 30/12, still defined for saved programs
const LEGACY = ['vbot_move_distance', 'vbot_turn_angle', 'vbot_move_time', 'vbot_move'];
const ORDER = ['setup', 'set_speed', 'move_cm', 'turn', 'move_seconds', 'move_start', 'set_wheels', 'stop', 'distance',
  'angle', 'reset', 'setup_gripper', 'gripper', 'line_detect', 'line_read', 'sonar_read', 'sonar_compare', 'color_read',
  'color_is', 'color_is_builtin', 'turn_wheel', 'battery'].map((t) => 'vbot_' + t);
check(types.join() === ORDER.join(), 'toolbox has the 22 blocks in order (' + types.join(' ').replace(/vbot_/g, '') + ')');
check(defined.slice().sort().join() === types.concat(LEGACY).sort().join(),
  'defined vbot_ blocks: the toolbox ones and the 4 old speed blocks');
const labels = [...toolbox.matchAll(/<label text="([^"]+)"/g)].map((m) => m[1]);
check(JSON.stringify(labels) === JSON.stringify(['Di chuyển', 'Càng kẹp', 'Line 5 mắt', 'Siêu âm', 'Màu', 'Kiểm tra robot']),
  'toolbox labels: ' + labels.join(', '));
check(types[0] === 'vbot_setup', 'setup block is first');
check(/<label text="Càng kẹp"[^>]*><\/label>\s*<block type="vbot_setup_gripper">/.test(toolbox),
  'gripper setup block is first under "Càng kẹp"');

const ws0 = new Blockly.Workspace();
let built = 0;
const problems = [];
for (const m of toolbox.matchAll(/<block type="([a-z_0-9]+)">?[\s\S]*?<\/block>/g)) {
  try {
    const dom = textToDom('<xml xmlns="https://developers.google.com/blockly/xml">' + m[0] + '</xml>');
    Blockly.Xml.domToWorkspace(dom, ws0);
    built++;
  } catch (e) {
    problems.push(m[1] + ': ' + e.message);
  }
}
check(built === 22 && problems.length === 0, 'every toolbox block (with its sample values) builds ' + problems.join('; '));
const tips = [];
for (const b of ws0.getTopBlocks(false)) {
  if (!b.type.startsWith('vbot_')) continue;
  const tip = typeof b.tooltip === 'function' ? b.tooltip() : b.tooltip;
  if (!tip || tip.startsWith('VBOT_') || tip.includes('\n')) tips.push(b.type);
  const icon = b.inputList[0].fieldRow[0];
  if (!icon || !(icon instanceof Blockly.FieldImage)) tips.push(b.type + ' (no icon first)');
}
check(tips.length === 0, 'every block starts with an icon and has a one-line tooltip ' + tips.join(', '));

const gripperSetup = new Blockly.Workspace().newBlock('vbot_setup_gripper');
const ports = gripperSetup.getField('PORT').getOptions().map((o) => o[1]);
check(gripperSetup.getFieldValue('PORT') === 'M3' && ports.join() === 'M1,M2,M3,M4',
  'gripper setup: ports M1..M4, M3 preselected (' + gripperSetup.getFieldValue('PORT') + ' of ' + ports + ')');
const portCode = ports.map((p) => {
  gripperSetup.setFieldValue(p, 'PORT');
  Blockly.Python.init(gripperSetup.workspace);
  return Blockly.Python.blockToCode(gripperSetup);
});
check(portCode.join('') === ports.map((p) => 'robot.setup_gripper(' + p + ')\n').join(''),
  'gripper setup generates one call per port: ' + portCode.join('').trim().split('\n').join(' / '));

// gripper block: seconds, 2 in the toolbox; a program saved before 29/12 (no SECONDS) still opens and gets 2
const gripperCode = (xml) => {
  const w = new Blockly.Workspace();
  Blockly.Xml.domToWorkspace(textToDom('<xml xmlns="https://developers.google.com/blockly/xml">' + xml + '</xml>'), w);
  Blockly.Python.init(w);
  return Blockly.Python.blockToCode(w.getTopBlocks(false)[0]);
};
const gripperTool = toolbox.match(/<block type="vbot_gripper">[\s\S]*?<\/block>/);
check(!!gripperTool && gripperCode(gripperTool[0]) === "await robot.gripper('open', 2)\n",
  'gripper toolbox block: 2 seconds: ' + (gripperTool && gripperCode(gripperTool[0]).trim()));
const oldGripper = gripperCode('<block type="vbot_gripper"><field name="ACTION">close</field></block>');
check(oldGripper === "await robot.gripper('close', 2)\n", 'gripper block saved without SECONDS: ' + oldGripper.trim());
const gripperRow = Blockly.Msg.VBOT_GRIPPER;
check(gripperRow === '%1 %2 càng trong %3 giây', 'gripper text: ' + gripperRow);

check(/<label text="Kiểm tra robot"[^>]*><\/label>\s*<block type="vbot_turn_wheel">[\s\S]*?<\/block>\s*<block type="vbot_battery">/.test(toolbox) &&
  types.slice(-2).join() === 'vbot_turn_wheel,vbot_battery', 'debug group is last in the toolbox');

const wheelWs = new Blockly.Workspace();
const wheel = wheelWs.newBlock('vbot_turn_wheel');
const options = (name) => wheel.getField(name).getOptions().map((o) => o[1]).join();
check(options('WHEEL') === 'left,right,both' && options('DIR') === 'forward,backward',
  'turn wheel: wheel ' + options('WHEEL') + ', direction ' + options('DIR'));
Blockly.Python.init(wheelWs);
check(Blockly.Python.blockToCode(wheel) === "await robot.turn_wheel('left', 'forward', 0, 30)\n",
  'turn wheel with empty sockets: 0 revolutions, speed 30: ' + Blockly.Python.blockToCode(wheel).trim());

// ---------------------------------------------------------------- set speed, moves without a speed, saved programs

const codeOf = (xml) => {
  const w = new Blockly.Workspace();
  Blockly.Xml.domToWorkspace(textToDom('<xml xmlns="https://developers.google.com/blockly/xml">' + xml + '</xml>'), w);
  Blockly.Python.init(w);
  const code = Blockly.Python.blockToCode(w.getTopBlocks(false)[0]);
  return (Array.isArray(code) ? code[0] : code).trim();   // value blocks give [code, order]
};
const num = (name, v) => `<value name="${name}"><shadow type="math_number"><field name="NUM">${v}</field></shadow></value>`;
const fromToolbox = (type) => toolbox.match(new RegExp('<block type="' + type + '">(?:</block>|[\\s\\S]*?\n    </block>)'))[0];
const sameCode = (cases, what) => {
  const wrong = cases.map(([xml, want]) => [codeOf(xml), want]).filter(([got, want]) => got !== want);
  check(wrong.length === 0, what + wrong.map(([got, want]) => ' got ' + got + ', want ' + want).join(';'));
};

sameCode([
  [fromToolbox('vbot_set_speed'), 'robot.set_speed(50)'],
  [fromToolbox('vbot_move_cm'), "await robot.move_distance('forward', 30)"],
  [fromToolbox('vbot_turn'), "await robot.turn_angle('right', 90)"],
  [fromToolbox('vbot_move_seconds'), "await robot.move_time('forward', 2)"],
  [fromToolbox('vbot_move_start'), "await robot.move('forward')"],
  [fromToolbox('vbot_line_detect'), 'robot.line_match(0, 0, 1, 0, 0)'],
  [fromToolbox('vbot_line_read'), 'robot.line_read(3)'],
], 'toolbox defaults of the speed, move and line blocks:');
sameCode([
  ['<block type="vbot_set_speed"></block>', 'robot.set_speed(50)'],
  ['<block type="vbot_move_cm"><field name="DIR">backward</field></block>', "await robot.move_distance('backward', 0)"],
  ['<block type="vbot_turn"><field name="DIR">left</field></block>', "await robot.turn_angle('left', 0)"],
  ['<block type="vbot_move_seconds"><field name="DIR">left</field></block>', "await robot.move_time('left', 0)"],
  ['<block type="vbot_move_start"><field name="DIR">right</field></block>', "await robot.move('right')"],
], 'new blocks with empty sockets:');
sameCode([
  ['<block type="vbot_move_distance"><field name="DIR">backward</field>' + num('CM', 20) + num('SPEED', 70) + '</block>',
    "await robot.move_distance('backward', 20, 70)"],
  ['<block type="vbot_turn_angle"><field name="DIR">left</field>' + num('DEG', 45) + num('SPEED', 30) + '</block>',
    "await robot.turn_angle('left', 45, 30)"],
  ['<block type="vbot_move_time"><field name="DIR">right</field>' + num('SPEED', 20) + num('SECONDS', 3) + '</block>',
    "await robot.move_time('right', 3, 20)"],
  ['<block type="vbot_move"><field name="DIR">backward</field>' + num('SPEED', 80) + '</block>',
    "await robot.move('backward', 80)"],
  ['<block type="vbot_move_distance"></block>', "await robot.move_distance('forward', 0, 50)"],
  ['<block type="vbot_turn_angle"></block>', "await robot.turn_angle('left', 0, 50)"],
  ['<block type="vbot_move_time"></block>', "await robot.move_time('forward', 0, 50)"],
  ['<block type="vbot_move"></block>', "await robot.move('forward', 50)"],
], 'programs saved with the old speed blocks open and generate the same code:');

const lineRead = new Blockly.Workspace().newBlock('vbot_line_read').outputConnection.getCheck();
check(lineRead.join() === 'Boolean,Number', 'line eye block fits "if" and number sockets: ' + lineRead);

// direction dropdowns: arrow pictures, the alt text says the direction
const arrows = (type) => new Blockly.Workspace().newBlock(type).getField('DIR').getOptions();
const picture = (name) => 'data:image/svg+xml;charset=utf-8,' + encodeURIComponent(VBOT_ICONS[name]);
const arrowCheck = (lang, names) => {
  const straight = [['a_up', names[0], 'forward'], ['a_dn', names[1], 'backward']];
  const all = straight.concat([['a_ccw', names[3], 'left'], ['a_cw', names[2], 'right']]);
  const wrong = [['vbot_move_cm', straight], ['vbot_turn', [['a_cw', names[2], 'right'], ['a_ccw', names[3], 'left']]],
    ['vbot_move_seconds', all], ['vbot_move_start', all]].filter(([type, want]) => {
    const got = arrows(type);
    return got.length !== want.length || want.some(([icon, alt, value], i) =>
      got[i][0].src !== picture(icon) || got[i][0].alt !== alt || got[i][1] !== value);
  }).map(([type]) => type);
  check(wrong.length === 0, lang + ': arrow dropdowns, alt ' + names.join(' / ') + ' ' + wrong.join(', '));
};
arrowCheck('vi', ['tới', 'lùi', 'quay phải', 'quay trái']);
load('languages/en.js');
load('definition.js');
arrowCheck('en', ['forward', 'backward', 'turn right', 'turn left']);
load('languages/vi.js');
load('definition.js');

// every icon is well formed XML and used, and the images folder has no other file
const iconNames = Object.keys(VBOT_ICONS);
let badXml = '';
try {
  execFileSync('python3', ['-c', 'import json,sys,xml.etree.ElementTree as E\n' +
    'for n,s in json.load(sys.stdin).items():\n' +
    ' assert E.fromstring(s).tag=="{http://www.w3.org/2000/svg}svg", n'], { input: JSON.stringify(VBOT_ICONS), stdio: 'pipe' });
} catch (e) {
  badXml = String(e.stderr);
}
check(badXml === '' && iconNames.length === 17, iconNames.length + ' icons parse as SVG XML ' + badXml);
const source = fs.readFileSync(path.join(ROOT, 'definition.js'), 'utf8').replace(/ICONS BEGIN[\s\S]*ICONS END/, '');
const unused = iconNames.filter((n) => !source.includes('"' + n + '"'));
check(unused.length === 0, 'no unused icon ' + unused.join(', '));

// ---------------------------------------------------------------- sample program

const print = (inner, next) => `<block type="text_print"><value name="TEXT">${inner}</value>${next ? '<next>' + next + '</next>' : ''}</block>`;
const text = (s) => `<block type="text"><field name="TEXT">${s}</field></block>`;
const chain = (blocks) => blocks.reduceRight((acc, b) => b.replace('%NEXT%', acc ? '<next>' + acc + '</next>' : ''), '');
const ifThen = (cond, body) => `<block type="controls_if"><value name="IF0">${cond}</value><statement name="DO0">${body}</statement>%NEXT%</block>`;
const st = (type, inner) => `<block type="${type}">${inner || ''}%NEXT%</block>`;
const printSt = (inner) => `<block type="text_print"><value name="TEXT">${inner}</value>%NEXT%</block>`;

const program = chain([
  st('vbot_setup', '<field name="LEFT">E1</field><field name="RIGHT">E2</field>'),
  st('vbot_reset'),
  // the speed blocks first: there and back, so the rest of the program starts where the robot stands
  st('vbot_set_speed', num('SPEED', 30)),
  st('vbot_move_cm', '<field name="DIR">forward</field>' + num('CM', 10)),
  st('vbot_move_cm', '<field name="DIR">backward</field>' + num('CM', 10)),
  st('vbot_turn', '<field name="DIR">right</field>' + num('DEG', 45)),
  st('vbot_turn', '<field name="DIR">left</field>' + num('DEG', 45)),
  st('vbot_move_seconds', '<field name="DIR">forward</field>' + num('SECONDS', 0.5)),
  st('vbot_move_seconds', '<field name="DIR">backward</field>' + num('SECONDS', 0.5)),
  st('vbot_move_start', '<field name="DIR">left</field>'),
  st('vbot_stop'),
  st('vbot_move_distance', '<field name="DIR">forward</field>' + num('CM', 30) + num('SPEED', 50)),
  st('vbot_turn_angle', '<field name="DIR">right</field>' + num('DEG', 90) + num('SPEED', 50)),
  st('vbot_move_time', '<field name="DIR">left</field>' + num('SPEED', 50) + num('SECONDS', 1)),
  st('vbot_move', '<field name="DIR">forward</field>' + num('SPEED', 40)),
  st('vbot_set_wheels', num('LEFT', 30) + num('RIGHT', -30)),
  st('vbot_stop'),
  printSt('<block type="vbot_distance"></block>'),
  printSt('<block type="vbot_angle"></block>'),
  st('vbot_setup_gripper', '<field name="PORT">M2</field>'),
  st('vbot_gripper', '<field name="ACTION">open</field>' + num('SECONDS', 1.5)),
  st('vbot_gripper', '<field name="ACTION">close</field>'),   // saved before 29/12: no SECONDS
  `<block type="variables_set"><field name="VAR">learned</field><value name="VALUE"><block type="vbot_color_read"></block></value>%NEXT%</block>`,
  printSt('<block type="variables_get"><field name="VAR">learned</field></block>'),
  ifThen('<block type="vbot_color_is"><value name="COLOR"><block type="variables_get"><field name="VAR">learned</field></block></value></block>',
    print(text('same colour'))),
  ifThen('<block type="vbot_color_is_builtin"><field name="COLOR">red</field></block>', print(text('red'))),
  ifThen('<block type="logic_operation"><field name="OP">AND</field><value name="A"><block type="vbot_line_detect">' +
    '<field name="S1">0</field><field name="S2">1</field><field name="S3">1</field><field name="S4">0</field><field name="S5">0</field>' +
    '</block></value><value name="B"><block type="vbot_sonar_compare"><field name="OP">&lt;</field>' + num('CM', 30) +
    '</block></value></block>', print(text('line and obstacle'))),
  printSt('<block type="vbot_line_read"><field name="EYE">3</field></block>'),
  printSt('<block type="vbot_sonar_read"></block>'),
  st('vbot_move', '<field name="DIR">backward</field>' + num('SPEED', 30)),
  `<block type="controls_whileUntil"><field name="MODE">UNTIL</field><value name="BOOL"><block type="vbot_sonar_compare">` +
    '<field name="OP">&gt;</field>' + num('CM', 40) + '</block></value>%NEXT%</block>',
  st('vbot_stop'),
  printSt('<block type="vbot_distance"></block>'),
  st('vbot_turn_wheel', '<field name="WHEEL">both</field><field name="DIR">backward</field>' + num('REVS', 0.5) + num('SPEED', 30)),
  printSt('<block type="vbot_battery"></block>'),
]);

const ws = new Blockly.Workspace();
Blockly.Xml.domToWorkspace(textToDom('<xml xmlns="https://developers.google.com/blockly/xml">' + program + '</xml>'), ws);
const usedTypes = new Set(ws.getAllBlocks(false).map((b) => b.type).filter((t) => t.startsWith('vbot_')));
check(usedTypes.size === 26, 'sample program uses all 26 blocks (' + usedTypes.size + ')');
const code = Blockly.Python.workspaceToCode(ws);
const expect = [
  'from vbot import *', 'await robot.setup(E1, E2)', 'robot.reset_distance_angle()',
  'robot.set_speed(30)', "await robot.move_distance('forward', 10)", "await robot.turn_angle('left', 45)",
  "await robot.move_time('backward', 0.5)", "await robot.move('left')",
  "await robot.move_distance('forward', 30, 50)", "await robot.turn_angle('right', 90, 50)",
  "await robot.move_time('left', 1, 50)", "await robot.move('forward', 40)", 'await robot.set_wheels(30, -30)',
  'await robot.stop()', 'print(robot.distance())', 'print(robot.angle())', 'robot.setup_gripper(M2)',
  "await robot.gripper('open', 1.5)",
  "await robot.gripper('close', 2)", 'learned = robot.color()', 'if robot.is_color(learned):', "if robot.is_color('red'):",
  'if robot.line_match(0, 1, 1, 0, 0) and robot.sonar_cm() < 30:', 'print(robot.line_read(3))', 'print(robot.sonar_cm())',
  "await robot.turn_wheel('both', 'backward', 0.5, 30)", 'print(robot.battery())',
];
const absent = expect.filter((e) => !code.includes(e));
check(absent.length === 0, 'generated Python has the expected calls ' + absent.join(' | '));
const imports = code.split('\n').filter((l) => l === 'from vbot import *').length;
check(imports === 1, 'one import line');

// runnable file: imports at module level, the rest in an async main() run by the OhStem loop
const top = [];
const body = [];
for (const line of code.split('\n')) {
  if (/^(from|import) /.test(line)) top.push(line);
  else if (/^[A-Za-z_][A-Za-z_0-9]* = None$/.test(line)) top.push(line);
  else body.push(line);
}
const globals = top.filter((l) => / = None$/.test(l)).map((l) => l.split(' ')[0]);
const out = ['# Generated by tests/blocks_test.js (Blockly ' + version + ') from a sample program using every VISION BOT block.']
  .concat(top, ['', '', 'async def main():'], globals.length ? ['  global ' + globals.join(', ')] : [],
    body.filter((l) => l.trim()).map((l) => '  ' + l),
    ['', '', 'try:', '  from yolo_uno import run_loop', 'except ImportError:', '  import asyncio', '  run_loop = asyncio.run',
      'run_loop(main())', '']);
fs.writeFileSync(OUT, out.join('\n'));
console.log('wrote ' + OUT);
const mpy = process.env.VBOT_MPY_CROSS || path.join(ROOT, '.venv', 'bin', 'mpy-cross');
if (fs.existsSync(mpy)) {
  try {
    execFileSync(mpy, ['-o', OUT.replace(/\.py$/, '.mpy'), OUT]);
    check(true, 'mpy-cross compiles the generated program');
  } catch (e) {
    check(false, 'mpy-cross compiles the generated program: ' + e.stderr);
  }
} else {
  console.log('skip mpy-cross (no ' + mpy + '; set VBOT_MPY_CROSS)');
}
console.log('---- generated Python ----\n' + code);
console.log(failed + ' failed');
process.exit(failed ? 1 : 0);
