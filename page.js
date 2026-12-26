// The page behind the QR code. The map is made from the letters after the # in the address and from nothing else.
// What the lost robots have seen, and what they made of it, comes from media/robots.js, written by realBuilding.m.
'use strict';

const ALPHABET = '0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ$*+-./:';

function unpack(letters) {
  // GridMap.loadQR, unpack and recode (see GridMap.m) once more: letters to bytes to squares, -1 floor, 0 never seen, 1 wall.
  const v = Array.from(letters, l => ALPHABET.indexOf(l)), b = [];
  for (let i = 0; i < v.length; i += 3) {
    const two = v[i] + 43*v[i+1] + 43**2*v[i+2];
    b.push(Math.min(two >> 8, 255), two & 255);
  }
  const word = i => b[i] + 256*b[i+1], metres = i => (word(i) << 16 >> 16)/100;
  const map = {cell: b[2]/100, rows: word(3), cols: word(5), x: metres(7), y: metres(9), read: [], walls: []};
  if (v.includes(-1) || v.length % 3 || b[0] !== 71 || b[1] !== 77 || !(map.cell*map.rows*map.cols) || Math.max(map.rows, map.cols) > 1000)
    throw Error('These letters do not hold a map.');

  const H = map.rows + 3, S = new Int8Array(H*(map.cols + 1));       // the squares, with a border of never seen
  const seen = new Float64Array(4*243).fill(.5);                     // yes and no to both questions, for each pattern of the neighbours
  let low = 0, high = 2**48 - 1, value = 0, next = 11;
  const more = () => { value = value % 2**40*256 + (b[next++] || 0) };
  for (let k = 0; k < 6; k++) more();
  for (let c = 1; c <= map.cols; c++) {
    for (let i = c*H + 2; i < c*H + 2 + map.rows; i++) {
      const near = 4*(121 + 81*S[i-1] + 27*S[i-H] + 9*S[i-H-1] + 3*S[i-H+1] + S[i-2]);
      for (let q = near; q < near + 4; q += 2) {                     // is it floor? If not, is it wall?
        const cut = low + Math.floor((high - low)*seen[q]/(seen[q] + seen[q+1])), yes = value <= cut;
        if (yes) high = cut; else low = cut + 1;
        seen[yes ? q : q + 1]++;
        while (Math.floor(low/2**40) === Math.floor(high/2**40)) {
          low = low % 2**40*256;
          high = high % 2**40*256 + 255;
          more();
        }
        if (yes) { S[i] = q - near - 1; break }
      }
      if (S[i] > 0) map.walls.push([map.x + (i - c*H - 1.5)*map.cell, map.y + (c - .5)*map.cell]);
    }
    map.read.push(c < map.cols ? Math.min(Math.ceil((next - 6)*1.5), v.length) : v.length);          // the letters it took to get this far
  }
  map.at = (r, c) => S[(c + 1)*H + r + 2];
  return map;
}

function place([x, y, h], [u, v]) {
  return [x + u*Math.cos(h) - v*Math.sin(h), y + u*Math.sin(h) + v*Math.cos(h)];
}

function lay(map, piece, me, spot) {
  // Put the robot down near this spot, turned and shifted so that the walls it has seen fall on walls of the map.
  const n = [map.rows, map.cols].map(k => Math.ceil(k*map.cell*10) + 10);
  if (!map.near) {                                                   // 1 at a wall, 0 well away from one, every 10 cm
    map.near = new Float32Array(n[0]*n[1]);
    for (const [x, y] of map.walls) {
      const r = Math.round((x - map.x)*10) + 5, c = Math.round((y - map.y)*10) + 5;
      for (let i = r - 5; i < r + 5; i++) for (let j = c - 5; j < c + 5; j++) {
        const gap = Math.hypot(...[(i - 4.5)/10 + map.x - x, (j - 4.5)/10 + map.y - y].map(d => Math.max(Math.abs(d) - map.cell/2, 0)));
        map.near[i*n[1] + j] = Math.max(map.near[i*n[1] + j] || 0, Math.exp(-((gap/.15)**2)/2));
      }
    }
  }
  let best = {fit: -1};
  for (let turn = -6; turn < 280; turn += turn % 90 === 6 ? 78 : 2) {  // both maps run along the walls, give or take a few degrees
    const h = turn*Math.PI/180, at = [spot[0] - map.x + .5, spot[1] - map.y + .5, h];
    const seen = piece.walls.map(([x, y]) => place(at, [x - me[0], y - me[1]]).map(d => Math.floor(10*d)));
    for (let dx = -14; dx <= 14; dx++) for (let dy = -14; dy <= 14; dy++) {
      const far = Math.hypot(dx, dy)/10;
      if (far > 1.4) continue;
      let sum = 0;
      for (const s of seen) {
        const i = s[0] + dx, j = s[1] + dy;
        if (i >= 0 && i < n[0] && j >= 0 && j < n[1]) sum += map.near[i*n[1] + j];
      }
      const fit = sum/seen.length - far/50;                          // where several spots fit alike, the nearest one
      if (fit > best.fit) best = {fit, pose: [spot[0] + dx/10, spot[1] + dy/10, h + me[2]]};
    }
  }
  return best.pose;
}

function same(a, b) {                                                // the rule for the robots: within 50 cm and 10 degrees
  return Math.hypot(a[0] - b[0], a[1] - b[1]) <= .5 && Math.abs(Math.sin((a[2] - b[2])/2)) <= Math.sin(Math.PI/36);
}

if (typeof document === 'undefined') module.exports = {unpack, lay, same};    // for check.js
else {
  const $ = id => document.getElementById(id), known = page.letters;
  let map, shown, scale, run = 0;                                    // the map, how much of it is unpacked, real pixels per metre, and which unpacking is going on
  let round, look, piece, laid, aim, places, right, metres;          // the game: which robot, which of its looks, and where the visitor puts it
  let changed = 0;                                                   // when the screen last changed: the second tap of a double tap must not press what comes next

  const show = (...ids) => { for (const id of ['front', 'stage', 'buttons', 'more']) $(id).hidden = !ids.includes(id) };

  function say(title, text, ...buttons) {
    const keyboard = $('buttons').contains(document.activeElement);
    changed = performance.now();
    $('title').textContent = title;
    $('text').textContent = text.replace(/(\d) m\b/g, '$1\u00a0m');           // no line break between a number and its unit
    $('buttons').replaceChildren(...buttons.map(([label, act]) => {
      const b = document.createElement('button');
      b.textContent = label;
      b.onclick = act;
      return b;
    }));
    if (keyboard) $('buttons').firstChild?.focus();
  }

  // A map as a picture with one pixel per square, in colours for floor, never seen and wall
  function picture(map, colours) {
    const c = document.createElement('canvas');
    c.width = map.rows;
    c.height = map.cols;
    const p = c.getContext('2d'), dots = p.createImageData(map.rows, map.cols);
    for (let j = 0; j < map.cols; j++) for (let i = 0; i < map.rows; i++) dots.data.set(colours[map.at(i, j) + 1], 4*(j*map.rows + i));
    p.putImageData(dots, 0, 0);
    return c;
  }
  const PLAIN = [[255, 255, 255, 255], [0, 0, 0, 0], [0, 0, 0, 255]], BLUE = [[70, 110, 255, 110], [0, 0, 0, 0], [20, 40, 170, 255]];

  // Draw in metres, with x up and y to the left: the building is long, and phones are held upright
  function pen(canvas, xTop, yLeft) {
    const g = canvas.getContext('2d');
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.clearRect(0, 0, canvas.width, canvas.height);
    g.setTransform(0, -scale, -scale, 0, yLeft*scale, xTop*scale);
    g.imageSmoothingEnabled = false;
    return g;
  }
  function paint(g, map, colours, cols = map.cols) {
    if (cols) g.drawImage(picture(map, colours), 0, 0, map.rows, cols, map.x, map.y, map.rows*map.cell, cols*map.cell);
  }
  function robot(g, pose, pale) {
    g.fillStyle = pale ? '#ffd7ce' : '#e13219';
    g.strokeStyle = '#e13219';
    g.lineWidth = .1;
    g.beginPath();
    for (const p of [[.9, 0], [-.6, .5], [-.3, 0], [-.6, -.5]]) g.lineTo(...place(pose, p));
    g.closePath();
    g.fill();
    g.stroke();
  }

  function draw() {
    const box = $('stage').getBoundingClientRect(), dpr = devicePixelRatio || 1, m = $('map');
    const k = dpr*Math.min(box.height/map.rows, (box.width - 10)/2/map.cols);                         // real pixels per square
    scale = k/map.cell;
    for (const [side, squares] of [['height', map.rows], ['width', map.cols]]) {
      m[side] = k*squares;                                           // the canvas cuts this to whole pixels, and at just that size it stays sharp
      m.style[side] = m[side]/dpr + 'px';
    }
    const g = pen(m, map.x + map.rows*map.cell, map.y + map.cols*map.cell);
    paint(g, map, PLAIN, shown);
    if (laid) {
      const me = now().me, h = laid[2] - me[2], [x, y] = place([0, 0, h], me);
      g.save();
      g.translate(laid[0] - x, laid[1] - y);
      g.rotate(h);
      paint(g, piece, BLUE);
      g.restore();
      robot(g, laid);
    }
    for (const p of places || []) robot(g, p, true);
    if (aim) {
      g.lineWidth = .15;
      g.strokeStyle = 'rgb(225 50 25)';
      g.strokeRect(aim[0] - .5, aim[1] - .5, 1, 1);
    }
    $('letters').hidden = Boolean(piece);
    $('piece').hidden = !piece;
    const room = $('side').getBoundingClientRect();
    $('letters').style.fontSize = Math.min(18, Math.sqrt(room.width*room.height/$('letters').childElementCount/.8)) + 'px';   // .8 leaves room for the iPhone's wide letters
    if (piece) {
      const p = $('piece'), wide = [piece.rows, piece.cols].map(n => n*piece.cell + 1.5);
      p.height = Math.min(room.height*dpr, wide[0]*scale);
      p.width = Math.min(room.width*dpr, wide[1]*scale);
      p.style.height = p.height/dpr + 'px';
      p.style.width = p.width/dpr + 'px';
      const f = pen(p, piece.x + piece.rows*piece.cell + .5, piece.y + piece.cols*piece.cell + .5);
      paint(f, piece, PLAIN);
      robot(f, now().me);
    }
  }

  function open() {
    // Show whatever is after the # in the address
    let letters = location.hash.split('#').pop();
    try { letters = decodeURIComponent(letters) } catch {}
    const mine = ++run, begin = performance.now(), still = map && letters === known || matchMedia('(prefers-reduced-motion: reduce)').matches;
    piece = laid = aim = places = null;
    if (!letters) {
      show('front', 'more');
      return say('A building in a QR code', 'This square holds a map of a real office floor, about 40 metres long, drawn from a robot\'s laser. Tap it, or scan it with a phone, and find the lost robot.');
    }
    show('stage', 'buttons');
    try {
      if (letters !== known && known.startsWith(letters)) throw Error('Cut short');
      map = unpack(letters);
    } catch {
      show('buttons');
      return say('No map in here.', 'The letters in the address do not hold a map. Some may have got lost on the way.', ['Open the real one', () => { location.hash = known }]);
    }
    const wrong = letters.length === known.length ? [...known].flatMap((l, i) => l === letters[i] ? [] : i) : [], ours = letters.length === known.length && wrong.length < 100;
    say('Unpacking …', '');
    $('letters').replaceChildren(...Array.from(letters, (l, i) => {
      const s = document.createElement('span');
      s.textContent = l;
      if (wrong.includes(i) && ours) s.className = 'wrong';
      if (ours) s.onclick = () => change(letters, i);
      return s;
    }));

    (function step(time) {
      if (mine !== run) return;
      shown = still ? map.cols : Math.min(map.cols, Math.max(0, Math.ceil((time - begin)/25)));
      const spans = $('letters').children;
      for (let i = shown ? map.read[shown-1] - 1 : -1; i >= 0 && !spans[i].classList.contains('read'); i--) spans[i].classList.add('read');
      draw();
      if (shown < map.cols) return requestAnimationFrame(step);
      if (!ours) say('This building was in the code.', `${letters.length} letters make this map. It is not the office floor of the game.`, ['Open the office floor', () => { location.hash = known }]);
      else if (!wrong.length) say('This building was in the code.', `A real office floor, about 40 m long. These ${letters.length.toLocaleString('en')} letters are all it took. Tap one to change it.`,
        ['Find the robot', play], ['Change one letter', () => change(letters, 20 + Math.floor(200*Math.random()))]);
      else say(wrong.length === 1 ? 'One letter changed.' : `${wrong.length} letters changed.`,
        `Letter ${wrong[0] + 1} was ${known[wrong[0]]} and is ${letters[wrong[0]]} now. From there on the map unpacks wrong: it is made from these letters and nothing else.`,
        ['Put it back', () => { location.hash = known }]);
    })(begin);
  }

  function change(letters, i) {
    i = Math.min(Math.max(i, 18), letters.length - 4);               // the first 18 hold the size and place of the map, and the last 3 next to nothing
    const other = [...'0123456789'].filter(l => l !== letters[i]);
    location.hash = letters.slice(0, i) + other[Math.floor(other.length*Math.random())] + letters.slice(i + 1);
  }

  // The game
  const now = () => page.robots[round][look], sureAt = robot => robot.find(l => l.sure).metres;
  const drive = () => ['Not sure, drive on', () => { look++; see(`You have driven ${now().metres} m and seen more. Tap where the arrow is now.`) }];
  const more = () => look + 1 < page.robots[round].length ? [drive()] : [];

  function play() {
    show('stage', 'buttons');
    right = metres = 0;
    wake(0);
  }

  function wake(n) {
    round = n;
    look = 0;
    see('Next to the map is all you have seen, grey is unknown. You are the arrow. Tap your spot on the map. Your view may be turned.');
  }

  function see(text) {
    piece = unpack(now().piece);
    laid = aim = places = null;
    say(`Place ${round + 1} of ${page.robots.length}: where are you?`, text, ...more());
    draw();
  }

  function tap(spot) {
    if (!piece || places) return;
    laid = lay(map, piece, now().me, spot);
    say(`Place ${round + 1} of ${page.robots.length}: here?`, 'Do all blue walls lie on or right beside black ones? If not, tap somewhere else. This is the best fit near your finger.', ['I am sure', answer], ...more());
    draw();
  }

  function answer() {
    const {truth, sure, places: all} = now(), ok = same(laid, truth), its = sureAt(page.robots[round]);
    right += ok;
    metres += now().metres;
    laid = truth;
    places = all.filter(p => !same(p, truth));
    aim = null;
    say(ok ? 'Right, here you are.' : 'No, you are here.',
      (sure ? ok ? 'No other place fits as well. ' : 'It fits better here. ' : `${ok ? 'But that was luck: it' : 'It'} fits about as well at the ${places.length > 1 ? places.length + ' pale arrows' : 'pale arrow'}. `)
      + `In your place, the robot was sure ${its ? `after ${its} m` : 'at first sight'}.`,
      round + 1 < page.robots.length ? ['Next place', () => wake(round + 1)] : ['The result', finish]);
    draw();
  }

  function finish() {
    const n = page.robots.length, its = page.robots.reduce((sum, r) => sum + sureAt(r), 0);
    piece = null;
    show('buttons', 'more');
    say(`You found ${right} of ${n}.`, `${metres ? `You drove ${+metres.toFixed(1)} m.` : 'You never drove on.'} The robot found all ${n} and drove ${+its.toFixed(1)} m to be sure.`, ['Play again', play]);
    scrollTo(0, 0);
  }

  addEventListener('click', e => { if (performance.now() - changed < 400 && !(laid && e.target === $('map'))) { e.preventDefault(); e.stopPropagation() } }, true);
  $('map').onclick = e => {
    const m = $('map');
    aim = null;
    tap([map.x + (1 - e.offsetY/m.clientHeight)*map.rows*map.cell, map.y + (1 - e.offsetX/m.clientWidth)*map.cols*map.cell]);
  };
  $('map').onkeydown = e => {                                        // the same without a mouse or finger
    const step = {ArrowUp: [1, 0], ArrowDown: [-1, 0], ArrowLeft: [0, 1], ArrowRight: [0, -1]}[e.key];
    if (e.altKey || e.metaKey || !piece || places || !(step || aim && e.key === 'Enter')) return;
    e.preventDefault();
    if (!step) return tap(aim);
    const size = [map.rows*map.cell, map.cols*map.cell], from = [map.x, map.y];
    aim = size.map((s, i) => from[i] + (aim ? Math.min(Math.max(aim[i] - from[i] + step[i], 0), s) : s/2));
    draw();
  };
  $('code').href = '#' + known;
  onhashchange = open;
  onresize = () => { if (map && !$('stage').hidden) draw() };
  open();
}
