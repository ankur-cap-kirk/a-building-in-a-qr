// Does the page unpack the same maps as MATLAB, and does it accept the right answers in the game? check.m runs this if Node is installed.
const fs = require('fs'), assert = require('assert'), {unpack, lay, same} = require('./page.js');

for (const {letters, size, cells} of JSON.parse(fs.readFileSync(process.argv[2]))) {
  const map = unpack(letters);
  assert.deepStrictEqual([map.rows, map.cols], size);
  assert.strictEqual(Array.from(cells, (_, i) => map.at(i % map.rows, Math.floor(i/map.rows)) + 1).join(''), cells);
}

const page = new Function(fs.readFileSync('media/robots.js') + 'return page')(), map = unpack(page.letters);
page.robots.forEach((robot, r) => robot.forEach((look, n) => {
  assert(same(lay(map, unpack(look.piece), look.me, look.truth), look.truth), `Robot ${r + 1}, look ${n + 1}: the right spot is not accepted.`);
  assert(look.sure ? look.places.length === 1 && same(look.places[0], look.truth) : look.places.length > 1 && n + 1 < robot.length && !robot.slice(0, n).some(l => l.sure), `Robot ${r + 1}, look ${n + 1}: it is wrong, no longer sure, or still not sure at the end.`);
}));

for (const bad of ['', 'A', 'AAA', 'no map', '***************', page.letters.slice(0, -1), 'L*9' + '*'.repeat(999)]) assert.throws(() => unpack(bad), /do not hold a map/);
