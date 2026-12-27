// node test/serialweb/quick_trend.cjs [可选的 Teensy 串口日志]
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const html = fs.readFileSync(path.join(__dirname, '../../SerialWeb/SerialWeb.html'), 'utf8');
for (const script of html.matchAll(/<script>([\s\S]*?)<\/script>/g)) new vm.Script(script[1]);

// 直接执行页面的解析、选线和绘制函数，测试不另写一份解析器。
const defs = html.match(/^\s*const (?:QUICK_TREND_(?:MAX_\w+|HISTORY_MS)|CHART_COLORS) = .+?;$/gm);
const source = html.slice(html.indexOf('function formatQuickTrendValue('), html.indexOf('const BINARY_DATA_TYPES ='));
const trend = { channels: new Map(), candidates: new Map(), selected: new Set() };
const strokes = [];
const ctx = new Proxy({}, { get: (o, k) => (...args) => {
  if (k === 'moveTo' || k === 'lineTo') strokes.push([k, ...args]);
}});
const api = vm.runInNewContext(defs.join('\n') + '\n' + source +
  '\n({ ingestQuickTrendEvent, resetQuickTrend, quickTrendRows, toggleQuickTrendChannel, quickTrendReading, drawQuickTrend, describeQuickTrendChannel })', {
  state: { quickTrend: trend, ui: {} }, getEventDisplayText: e => e.text,
  normalizeTimestampMs: t => t, scheduleRefresh() {}, scheduleLocalPrefsSave() {},
  document: {}, window: {}, getComputedStyle: () => ({ getPropertyValue: () => '' }),
  refs: { quickTrendCanvas: { style: {}, getContext: () => ctx, getBoundingClientRect: () => ({ width: 960 }) } }
});
const feed = (text, timestamp = 1000) => api.ingestQuickTrendEvent({ direction: 'rx', text, timestamp });
const rows = (preset = 'auto') => {
  trend.preset = preset;
  const groups = api.quickTrendRows(trend);
  assert.ok(trend.selected.size <= 8);
  api.drawQuickTrend(groups);
  return [...trend.selected];
};
const cycle = (out) => {
  feed('[LOOP] st=1 n=500 dt_avg=2000 dt_max=2600 over2=2 over25=1 work_avg=155 work_max=211');
  feed('[I2CA] async=1 busy=0 drop=0 timeout=0 avg=20 submit_max=18 service_max=5');
  for (const id of [33, 65]) {
    feed('[M'+id+'] valid=1 pv=1 en=1 P=-1.2 V=0.5 I=1 est=0.34 ep=3 Pr=-0.35');
    feed('[MC'+id+'] en=1 fail=0 invalid=0 cmd=-0.3');
    feed('[G'+id+'] v=2 ok=1 ph=2.12 hz=0.7 cf=.85 q=-.1 amp=.32 ctr=.1 us=17 vf=-.2');
    feed('20:31:45.678 > [GC'+id+'] log_us=123 seq=23 ep=3 mem=1 ok=0 ph=0 cy=8 v=3 r=.617 T=1.2 Tu=1.3 why=7 sym=1.5 scy=7 old=-1.0000 ocy=1');
  }
  feed('[GD] v=2 cfg=1 active=1 warm=1 ok=1 L=0.32 R=-.32 out='+out+' mem=0 gate=1 lock=0 link=1 cmdL=0.31 cmdR=-0.31');
};

api.resetQuickTrend();
cycle(1);
cycle(1);
assert.ok(trend.channels.size > 80);
assert.deepEqual(rows(), ['M65.Pr','M33.Pr','GC65.ph','GC33.ph','GC65.Tu','GC33.Tu','GD.cmdL','GD.cmdR']);
assert.equal(trend.channels.get('GC65.ph').value, null);
assert.equal(trend.channels.get('GC65.old').value, null);
assert.equal(trend.channels.get('GC65.sym').value, 1.5);
assert.equal(trend.channels.get('GC65.r').value, .617);
assert.equal(trend.channels.get('GC65.Tu').value, null);
assert.equal(api.quickTrendReading('GC65.why',7), '等峰超时');
assert.equal(api.quickTrendReading('GC33.ph',Math.PI),'50.0%');
assert.ok(api.describeQuickTrendChannel('GC65.Tu').label.includes('当前周期'));
assert.deepEqual(rows('gc33'), ['M33.Pr','GC33.ph','GC33.sym','GC33.old','GC33.T','GC33.Tu','GC33.r','GC33.why']);
for (const p of ['gc65','cycles','motor','dofc']) assert.equal(rows(p).length, 8);
cycle(0);
assert.deepEqual(rows().slice(-2),['GD.L','GD.R']);
trend.selectionSaved = true;
trend.selected = new Set(['GC65.scy','GD.lock']);
cycle(1);
assert.deepEqual(rows('custom'),['GC65.scy','GD.lock']);

// B 口恢复了 8 个手选项，当前 Nano 只上报了其中的 ble。未到达的项不占名额。
api.resetQuickTrend();
trend.selectionSaved = true;
trend.selected = new Set(['ble','M65.Pr','M33.Pr','GC65.ph','GC33.ph','GD.L','GD.R','GD.lock']);
for (let n = 0; n < 2; ++n) {
  feed('[N] ms=30001 run=154351 rx=0 age=-1 bad=0 ov=0 ble=0');
  feed('[NBLE] ok=0 fail=0 us=0 max=0 defer=0');
  feed('[NACL] pending=0 capacity=4 blocked=0');
}
assert.equal(api.quickTrendRows(trend).length, 1);
assert.equal(trend.selected.size, 8);
for (const key of ['rx','age','bad','ov','ok','fail','defer']) {
  assert.ok(trend.channels.has(key));
  assert.equal(api.toggleQuickTrendChannel(trend, key), true);
}
assert.equal(api.quickTrendRows(trend).length, 8);
assert.equal(api.toggleQuickTrendChannel(trend, 'run'), false);
assert.equal(api.toggleQuickTrendChannel(trend, 'ble'), true);
assert.equal(api.toggleQuickTrendChannel(trend, 'run'), true);
assert.equal(api.quickTrendRows(trend).length, 8);
trend.selectionSaved = false;
assert.deepEqual(rows(), ['ble','rx','age','bad','ov','ok','fail','blocked']);

// 大量通用输出先到时，后续新版双髋字段仍能被识别。旧版 GC 缺少 Tu，回退到确认圈数。
api.resetQuickTrend();
for (let n = 0; n < 200; ++n) {
  feed('test' + n + '=1');
  feed('test' + n + '=2');
}
cycle(1);
cycle(1);
assert.deepEqual(rows(), ['M65.Pr','M33.Pr','GC65.ph','GC33.ph','GC65.Tu','GC33.Tu','GD.cmdL','GD.cmdR']);
api.resetQuickTrend();
for (let n = 0; n < 2; ++n) {
  feed('[GC65] log_us=123 seq=23 ep=3 mem=0 ok=1 ph=.1 cy=3');
  feed('[GC33] log_us=123 seq=23 ep=3 mem=0 ok=1 ph=3.1 cy=2');
}
assert.deepEqual(rows(), ['GC65.ph','GC33.ph','GC65.cy','GC33.cy']);

// 回零、失效、长时间缺帧处均不跨点连线。正常的小幅前进仍连线。
api.resetQuickTrend();
for (const [ms, ok, ph] of [[0,1,6],[50,1,.1],[100,0,0],[150,1,.2],[500,1,.3],[550,1,.4]]) {
  feed('[GC65] ok='+ok+' ph='+ph+' cy=2', 1000+ms);
}
trend.selectionSaved = true;
trend.selected.add('GC65.ph');
strokes.length = 0;
rows('custom');
assert.deepEqual(strokes.slice(-5).map(p=>p[0]),['moveTo','moveTo','moveTo','moveTo','lineTo']);

api.resetQuickTrend();
feed('a,b'); feed('1,2'); feed('2,3');
feed('{"x":1}'); feed('{"x":2}');
assert.deepEqual(rows(), ['a','b','x']);
assert.equal(trend.channels.get('a').value, 2);
console.log('PASS: serial trends, GC v3, shadow, commands, presets, manual selection, phase gaps, CSV and JSON.');

for (const log of process.argv.slice(2)) {
  api.resetQuickTrend();
  let n=0;
  for (const line of fs.readFileSync(log, 'utf8').split(/\r?\n/)) feed(line, ++n);
  console.log(path.basename(log), trend.channels.size, 'channels, selected:', rows().join(', '));
}
