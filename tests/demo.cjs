// Run the single-file demo with a minimal stand-in for the DOM, no browser or packages.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const html = fs.readFileSync(__dirname + '/../demo/index.html', 'utf8');
const elements = {};
for (const [, id, rest] of html.matchAll(/id="(\w+)"([^>]*)>/g)) {
  elements[id] = {value: rest.match(/value="([.\d]+)"/)?.[1]};
}
const presets = [...html.matchAll(/data-v="([^"]+)" data-w="([^"]+)"/g)]
  .map(([,v,w]) => ({dataset:{v,w},setAttribute(){}}));
let tick, csv;
const document = {
  getElementById: id => elements[id],
  querySelectorAll: selector => selector === 'input'
    ? [elements.speed,elements.yaw,elements.time] : presets,
  createElement: () => ({click(){}})
};
const context = vm.createContext({
  document, Blob,
  URL: {createObjectURL(blob){csv=blob;return 'local';}},
  setInterval(fn){tick=fn;return 1;}, clearInterval(){tick=null;}, setTimeout(){}
});
vm.runInContext(html.split('<script>')[1].split('</script>')[0], context);
const read = id => elements[id].textContent;
assert.equal(read('l'),'0.240 m/s');
assert.equal(read('r'),'0.360 m/s');
assert.equal(read('x'),'0.599 m');
assert.equal(read('y'),'0.558 m');
assert.equal(read('theta'),'85.9°');
presets[2].onclick();
assert.equal(read('y'),'-0.558 m');
assert.equal(read('l'),'0.360 m/s');
presets[3].onclick();
assert.equal(read('x'),'0.000 m');
assert.equal(read('y'),'0.000 m');
assert.equal(read('l'),'-0.120 m/s');
presets[0].onclick();
assert.equal(read('x'),'0.900 m');
elements.reset.onclick();
assert.equal(read('t'),'0.0 s');
elements.play.onclick();
for(let i=0; i<20; i++) tick();
assert.equal(tick,null);
assert.equal(read('x'),'1.200 m');
elements.csv.onclick();
csv.text().then(text=>{
  const rows=text.split('\n');
  assert.equal(rows.length,22);
  assert.equal(rows[21],'4.000000,1.200000,0.000000,0.000000,0.300000,0.300000');
  console.error('PASS  kinematics, presets, playback and CSV');
});
