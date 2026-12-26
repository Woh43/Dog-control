// Generate the static poster and opaque-link warning overlays offline.
import { chromium } from 'playwright-core';
import { strict as assert } from 'node:assert';
import { readFileSync, writeFileSync, createReadStream } from 'node:fs';
import { createServer } from 'node:http';
import { createHash } from 'node:crypto';
import { resolve } from 'node:path';

const directory = resolve(process.env.MODEL_DIR || '../../../custom_dog_description');
const urdf = readFileSync(resolve(directory, 'urdf/custom_dog.urdf'), 'utf8');
const files = Array.from(urdf.matchAll(/mesh filename="package:\/\/custom_dog_description\/(meshes\/\w+\.STL)"/g), m => m[1]);
const colors = Array.from(urdf.matchAll(/color rgba="([^"]+)"/g), m => m[1].split(' ').map(Number).map(Math.fround));
assert.equal(files.length, 17);
// Independent bitwise reference for the first frame. Clone the original
// byte ranges, without passing through a floating-point conversion.
const counts = [], hashes = [];
for (const file of files) {
    const stl = readFileSync(resolve(directory, file));
    const count = 3 * stl.readUInt32LE(80);
    counts.push(count);
    const expected = Buffer.allocUnsafe(24 * count);
    for (let i = 0; i < count; i++) {
        const face = 84 + 50 * Math.floor(i / 3);
        const point = face + 12 * (1 + i % 3);
        stl.copy(expected, 24 * i, point, point + 12);
        stl.copy(expected, 24 * i + 12, face, face + 12);
    }
    hashes.push(createHash('sha256').update(expected).digest('hex'));
}
const requests = [];
let deny = false;
const server = createServer((req, res) => {
    if (req.url === '/') {
        res.writeHead(200, {'Content-Type':'text/html'});
        res.end('<style>*{margin:0} #model{width:100vw;height:100vh}</style><div id="model"></div>');
        return;
    }
    const path = files.find(f => req.url === '/viewer/' + f);
    if (!path || deny) { res.writeHead(404); res.end(); return; }
    requests.push(path);
    createReadStream(resolve(directory, path)).pipe(res);
});
const executablePath = process.argv[2];
assert(executablePath, 'Usage: node snapshot.mjs /path/to/chromium [--write]');
const browser = await chromium.launch({ executablePath, args: ['--use-angle=swiftshader'] });
try {
    await new Promise(done => server.listen(0, '127.0.0.1', done));
    const page = await browser.newPage({viewport:{width:570, height:390}});
    const errors = [];
    page.on('pageerror', error => errors.push(error.message));
    await page.goto('http://127.0.0.1:' + server.address().port + '/');
    await page.addScriptTag({path:'robot.js'});
    await page.evaluate(() => {
        window.draws = 0;
        window.failures = 0;
        const proto = WebGLRenderingContext.prototype, draw = proto.drawArrays;
        window.counts = [];
        window.colors = [];
        window.ready = 0;
        window.hashes = [];
        const allocate = proto.bufferData, upload = proto.bufferSubData;
        let buffer;
        proto.bufferData = function(target, size, usage) {
            buffer = new Uint8Array(size);
            return allocate.apply(this, arguments);
        };
        proto.bufferSubData = function(target, offset, data) {
            buffer.set(new Uint8Array(data.buffer, data.byteOffset, data.byteLength), offset);
            if (offset + data.byteLength === buffer.length) {
                hashes.push(crypto.subtle.digest('SHA-256', buffer).then(bytes =>
                    Array.from(new Uint8Array(bytes), b => b.toString(16).padStart(2,'0')).join('')));
                buffer = null;
            }
            return upload.apply(this, arguments);
        };
        const rgba = proto.uniform4fv;
        proto.uniform4fv = function(...args) {
            if (!ready) colors.push(Array.from(args[1]));
            return rgba.apply(this, args);
        };
        proto.drawArrays = function(...args) {
            if (!ready) counts.push(args[2]);
            draws++;
            return draw.apply(this, args);
        };
        window.start = () => createDogViewer(document.getElementById('model'), {
            onFailure: message => { console.log('Fallback', message); failures++; },
            onReady: () => ready++,
        });
        window.viewer = start();
        if (!viewer) throw Error('No WebGL');
    });
    const shot = () => page.screenshot({omitBackground:true});
    const count = () => page.evaluate(() => draws);
    await page.waitForFunction(() => ready || failures);
    assert.equal(await page.evaluate(() => ready), 1);
    assert.deepEqual(requests, files);
    assert.deepEqual(await page.evaluate(() => counts), counts);
    assert.deepEqual(await page.evaluate(() => colors), colors);
    assert.deepEqual(await page.evaluate(() => Promise.all(hashes)), hashes);
    console.log('All', files.length, 'URDF colors and', counts.reduce((a,b) => a+b)/3, 'STL triangles and normals match');
    await page.waitForTimeout(180);  // Allow the first resize notification to settle.
    const poster = await shot();
    assert(poster.length > 5000, 'Blank canvas');
    const {image, pixels} = await page.evaluate(async posterBase64 => {
        const stand = new Image();
        stand.src = 'data:image/png;base64,' + posterBase64;
        await stand.decode();
        const {width, height} = stand;
        const sheet = viewer.alertTiles();
        if (width !== 570 || height !== 390 || sheet.width !== width*4 || sheet.height !== height*3)
            throw Error('Unexpected alert sprite dimensions');
        const ctx = sheet.getContext('2d');
        const image = sheet.toDataURL('image/png').split(',')[1];
        const pixels = [], coverage = new Uint16Array(width * height);
        for (let i = 0; i < 12; i++) {
            const tile = ctx.getImageData(width*(i%4), height*Math.floor(i/4), width, height).data;
            let count = 0;
            for (let j = 0; j < tile.length; j += 4) {
                if (!tile[j+3]) continue;
                if (tile[j] <= tile[j+1] || tile[j] <= tile[j+2]) throw Error('Unexpected alert color');
                coverage[j/4] += tile[j+3];
                count++;
            }
            pixels.push(count);
        }
        ctx.clearRect(0, 0, width, height);
        ctx.drawImage(stand, 0, 0);
        const poster = ctx.getImageData(0, 0, width, height).data;
        // Multiple links can share an antialiased edge. Their combined
        // samples must still fit within the coverage of the original model.
        if (coverage.some((alpha, i) => alpha > poster[i*4+3] + 3))
            throw Error('Alert extends outside the model or overlaps an occluder');
        return {image, pixels};
    }, poster.toString('base64'));
    assert(pixels.every(n => n > 0), 'One or more motor links are invisible');
    const alerts = Buffer.from(image, 'base64');
    console.log('Visible alert pixels by joint:', pixels.join(', '));
    assert(poster.equals(await shot()), 'Alert pass changed the poster');
    const initial = await count();
    await page.evaluate(() => {
        viewer.setJoints([1,2,3]);
        viewer.setJoints(Array(12).fill(NaN));
    });
    await page.waitForTimeout(160);
    assert.equal(await count(), initial, 'Unexpected idle redraw');
    await page.evaluate(() => {
        viewer.setActive(false);
        viewer.setJoints([0,1.2,-2, 0,.8,-1.5, 0,.8,-1.5, 0,1.2,-2]);
    });
    await page.waitForTimeout(160);
    assert.equal(await count(), initial, 'Inactive render');
    await page.evaluate(() => viewer.setActive(true));
    await page.waitForFunction(n => draws >= n+17, initial);
    assert(!poster.equals(await shot()), 'No pose change');
    await page.evaluate(() => viewer.setJoints(null));
    await page.waitForFunction(n => draws >= n+34, initial);
    assert(poster.equals(await shot()), 'Stand reset failed');
    deny = true;
    await page.evaluate(() => { viewer.dispose(); window.viewer = start(); });
    await page.waitForFunction(() => failures > 0);
    assert.deepEqual(await page.evaluate(() => {
        viewer.dispose();
        viewer.dispose();
        const leftover = document.querySelectorAll('canvas').length;
        window.viewer = start();
        document.querySelector('canvas').dispatchEvent(new Event('webglcontextlost'));
        const lost = document.querySelectorAll('canvas').length;
        HTMLCanvasElement.prototype.getContext = () => null;
        return [leftover, lost, start(), failures];
    }), [0, 0, null, 3]);
    assert.deepEqual(errors, []);
    if (process.argv.includes('--write')) {
        writeFileSync('stand.png', poster);
        writeFileSync('alerts.png', alerts);
    }
    console.log('WebGL pose, idle, pause, reset, disposal and fallback OK. Poster bytes:', poster.length);
} finally {
    server.close();
    await browser.close();
}
