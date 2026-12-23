// Run with node tests/web.cjs. Exercise the embedded script without a board.
const assert = require("node:assert/strict");
const vm = require("node:vm");
const html = require("node:fs").readFileSync(__dirname + "/../src/web/WebPage.h","utf8");
const el = () => ({
  style:{}, dataset:{}, classList:{toggle(){}}, appendChild(){},
  querySelector:el, addEventListener(name,fn){ this[name]=fn; }
});
const controls = Object.fromEntries([...html.matchAll(/id="(\w+)"/g)].map(m => [m[1],el()]));
const buttons = [...html.matchAll(/data-mode="(\w+)"/g)].map(m => ({...el(),dataset:{mode:m[1]}}));
const sent = [];
let tick;
const env = {
  location:{hostname:"stage"},
  document:{getElementById:id => controls[id],createElement:el,querySelectorAll:() => buttons},
  WebSocket:class {
    readyState = 1;
    bufferedAmount = 0;
    send(line){ sent.push(line); }
  },
  setInterval(fn){ tick = fn; },setTimeout(){}
};
vm.runInNewContext(html.split("<script>")[1].split("</script>")[0],env);
function state(board,run,off) {
  env.ws.onmessage({data:["STATE",board,run,off,2,25,3000,...Array(16).fill(0)].join(",")});
}
state(0,0,0);
tick();
assert.equal(sent.length,0);
buttons[1].click({currentTarget:buttons[1]});
tick();
assert.match(sent.pop(),/^GRID,(\d+,){15}\d+$/);
controls.pattern.onclick();
state(1,0,0);
controls.start.onclick();
state(1,1,0);
tick();
assert.deepEqual(sent,["PATTERN","START"]);
controls.btnRelease.onclick();
state(1,0,1);
assert.ok(controls.start.disabled);
assert.equal(sent.pop(),"RELEASE");
env.ws.onclose();
tick();
assert.equal(sent.length,2);
console.log("Web controls passed");
