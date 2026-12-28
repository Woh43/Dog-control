// End-to-end touch handling and link failure tests with a fake GATT peer.
// No network, bluetooth or ROS access. Run after npm ci in this directory.
import { chromium } from 'playwright-core';
import assert from 'node:assert/strict';

const executablePath = process.argv[2];
assert(executablePath, 'Usage: node test_pad.mjs /path/to/chromium');
const browser = await chromium.launch({ executablePath, args: ['--use-angle=swiftshader'] });
try {
    const page = await browser.newPage({ viewport: {width:844, height:390}, hasTouch:true, isMobile:true });
    page.setDefaultTimeout(4500);
    const errors = [];
    page.on('pageerror', e => errors.push(e.message));
    await page.route('**/*', route => route.request().url().startsWith('file:') ? route.continue() : route.abort());
    await page.addInitScript(() => {
        // A static client must not open a WebGL context or fetch a mesh.
        HTMLCanvasElement.prototype.getContext = () => { throw Error('Unexpected canvas'); };
        window.battery = null;
        window.diag = null;
        window.packets = [];
        const peer = new EventTarget();
        const control = {
            async writeValueWithResponse(packet) {
                packets.push(Array.from(new Int8Array(packet.buffer)));
                if(window.deferDrive && packet[2]===6 && packet[3]!==0){
                    window.deferDrive=false;
                    await new Promise(resolve=>{window.finishDrive=resolve});
                }
                if (window.stall) await new Promise(() => {});
            },
            async readValue() {
                const state = new DataView(new ArrayBuffer(20));
                state.setUint8(0, window.battery===null ? 0xb1 : 0xb2);
                state.setUint8(1, 3);
                state.setInt16(2, -325, true);
                state.setInt16(4, 400, true);
                state.setInt16(6, -32768, true);
                state.setUint8(8, window.battery ?? 65); // legacy B1 joint byte is not a charge
                if(window.diag){
                    state.setUint8(0, 0xb3);
                    state.setUint8(1, window.diag[0] ? 5 : 3);
                    state.setUint8(8, window.battery ?? 255);
                    new Uint8Array(state.buffer,9).set(window.diag);
                }
                if(window.targetFlags){
                    state.setUint8(0,0xb4);
                    state.setUint16(18,window.targetFlags,true);
                }
                return state;
            },
        };
        peer.gatt = {
            async connect() { return this; }, disconnect() {},
            async getPrimaryService() { return {getCharacteristic: async () => control}; },
        };
        Object.defineProperty(navigator, 'bluetooth', {value:{requestDevice:async () => peer}});
    });
    await page.goto(new URL('../index.html', import.meta.url).href);
    const connect = async () => {
        await page.click('#link');
        await page.waitForSelector('[data-action="3"]:enabled');
    };
    const hold = (n, ms) => page.locator('[data-action="'+n+'"]').click({delay:ms});
    await connect();
    await page.waitForSelector('#mode[data-mode="MPC_STANCE"]');
    assert.equal(await page.locator('canvas,.caption,#lite,#detail,script[src*="robot"]').count(), 0);
    assert(await page.locator('#model img').evaluate(el => el.complete && el.naturalWidth>0));
    assert.equal(await page.locator('#settings,#range,[data-speed],#options').count(),0);
    assert(await page.isHidden('#battery'));
    const modeBar=await page.locator('.actions').boundingBox();
    await page.evaluate(() => {window.battery=75});
    await page.waitForSelector('#battery:visible');
    assert.equal(await page.textContent('#battery span'),'75%');
    assert.deepEqual(await page.locator('.actions').boundingBox(),modeBar);
    await page.evaluate(() => {window.battery=0});
    await page.waitForFunction(() => document.querySelector('#battery span').textContent==='0%');
    await page.evaluate(() => {window.battery=null});
    await page.waitForSelector('#battery',{state:'hidden'});
    assert.deepEqual(await page.locator('.meters strong').allTextContents(), ['-0.33','0.40','—']);
    assert.deepEqual(await page.locator('.meters label').allTextContents(), ['vx m/s','vy m/s','wz rad/s']);
    await page.evaluate(() => {window.diag=[2,64,0,0,2,64,0,0,0,0,0]});
    await page.waitForSelector('#jointAlert:visible');
    assert.equal(await page.textContent('#jointAlert'),'右后髋通信异常');
    assert.equal(await page.locator('#highlight use').getAttribute('x'),'-1140');
    assert.equal(await page.locator('#highlight use').getAttribute('y'),'-390');
    assert(await page.isHidden('#battery'));
    await page.click('#logs');
    assert.match(await page.textContent('#logTiming b'),/^\d+\.\d ms$/);
    assert.equal(await page.locator('#logList li').count(),1);
    assert((await page.textContent('#logList')).includes('右后髋电机通信超时'));
    await page.evaluate(() => {window.diag=[2,64,0,0,0,0,0,0,2,64,0]});
    await page.waitForFunction(()=>document.querySelector('#jointAlert').textContent==='故障时 · 右后髋');
    await page.click('#logClose');
    await page.waitForSelector('#jointAlert',{state:'hidden'});
    assert.equal(await page.locator('#highlight use').count(),0);
    await page.click('#logs');
    assert((await page.textContent('#logList')).includes('故障仍锁存'));
    await page.evaluate(() => {window.diag=[2,64,0,0,6,255,15,5,0,0,0]});
    await page.waitForFunction(() => document.querySelectorAll('#highlight use').length===12);
    assert((await page.textContent('#logList')).includes('码 5'));
    assert.equal(await page.locator('#logList .error').count(),1);
    assert((await page.textContent('#logList li:first-child')).includes('右后髋电机通信超时'));
    await page.evaluate(() => {window.diag=[0,0,0,0,0,0,0,0,0,0,0]});
    await page.waitForSelector('#jointAlert',{state:'hidden'});
    await page.click('#logClose');
    assert(await page.isHidden('#logPanel'));
    await hold(3, 125);
    assert(await page.evaluate(() => packets.every(p => p[2] === 0)));
    assert(await page.locator('header #calibrate').isVisible());
    await hold(1, 180);
    assert(await page.evaluate(() => packets.every(p => p[2] === 0)));
    await hold(1, 1090);
    await page.waitForFunction(() => packets.filter(p => p[2] === 1).length === 3);
    await page.waitForFunction(() => packets.at(-1)[2] === 0);
    await hold(3, 800);
    await page.waitForSelector('.deck.enabled');
    const cdp = await page.context().newCDPSession(page);
    const point = async (selector, id, x, y) => {
        const r = await page.locator(selector).boundingBox();
        return {id, x:r.x+x*r.width, y:r.y+y*r.height};
    };
    const down = (type, touchPoints) => cdp.send('Input.dispatchTouchEvent', {type,touchPoints});
    const left = await point('#move',1,.5,.14), right = await point('#turn',2,.86,.5);
    // Hold one ATT write outstanding. A burst must replace pending axes,
    // never start concurrent writes or later drain a queue of old positions.
    await page.evaluate(()=>{window.deferDrive=true});
    await down('touchStart', [left]);
    await page.waitForFunction(()=>!!window.finishDrive);
    const beforeAck = await page.evaluate(()=>{
        const dial=document.querySelector('#move'), b=dial.getBoundingClientRect();
        const n=packets.length;
        const id=[...touches.keys()][0];
        for(let k=1;k<=80;k++){
            dial.dispatchEvent(new PointerEvent('pointermove',{
                pointerId:id,clientX:b.left+b.width*.5,clientY:b.top+b.height*(.14+.72*k/80)
            }));
        }
        const count=packets.length-n;
        window.finishDrive();
        return [n,count];
    });
    assert.equal(beforeAck[1],0);
    await page.waitForFunction(n=>packets.length>n,beforeAck[0]);
    assert.equal(await page.evaluate(n=>packets[n][3],beforeAck[0]),-100);
    await down('touchEnd', []);
    await page.waitForFunction(()=>packets.at(-1).slice(2).join()==='6,0,0,0,0');
    await down('touchStart', [left, right]);
    await page.waitForFunction(() => packets.some(p => p[2]===6 && p[3]===100 && p[4]===0 && p[5]===-100));
    await page.evaluate(()=>document.querySelector('#logs').click());
    assert(await page.isHidden('#logPanel'));
    await down('touchEnd', []);
    await page.waitForFunction(() => packets.at(-1).slice(2).join() === '6,0,0,0,0');
    await page.click('#logs');
    assert(await page.isVisible('#logPanel'));
    await page.waitForFunction(() => packets.at(-1).slice(2).join() === '0,0,0,0,0');
    assert(await page.isDisabled('#lock'));
    await page.click('#logClose');
    await hold(3, 800);
    await page.waitForSelector('.deck.enabled');
    await page.click('#lock');
    assert(await page.isDisabled('#lock'));
    await page.click('#estop');
    await page.waitForFunction(() => packets.filter(p => p[2]===5).length===3);
    await page.click('[data-transport="lan"]');
    assert.equal(await page.textContent('#state'), '未连接');
    assert.equal(await page.textContent('#vx'), '—');
    await page.click('[data-transport="ble"]');
    await connect();
    assert(await page.isDisabled('#lock'));
    await hold(3,800);
    await page.waitForSelector('.deck.enabled');
    await down('touchStart',[await point('#move',1,.14,.5),await point('#turn',2,.14,.5)]);
    await page.waitForFunction(()=>packets.at(-1).slice(2).join()==='6,0,100,100,0');
    await down('touchEnd',[]);
    await page.waitForFunction(()=>packets.at(-1).slice(2).join()==='6,0,0,0,0');
    await down('touchStart',[await point('#move',1,.5,.33)]);
    await page.waitForFunction(()=>packets.at(-1)[2]===6 && Math.abs(packets.at(-1)[3]-50)<=1);
    await down('touchEnd',[]);
    await page.waitForFunction(()=>packets.at(-1).slice(2).join()==='6,0,0,0,0');
    await page.evaluate(() => { window.stall=true; });
    await page.waitForFunction(() => document.querySelector('#state').textContent==='未连接');
    assert(await page.isDisabled('[data-action="3"]'));
    // Controller metadata travels with the diagnostics. Transport ACKs alone
    // must never enable the sticks on an identified controller.
    await page.evaluate(()=>{window.stall=false; window.targetFlags=0x1000; window.packets=[]});
    await connect();
    await page.waitForFunction(()=>document.querySelector('#target').textContent.includes('仿真'));
    assert.match(await page.textContent('#bleDelay'),/^\d+ ms$/);
    assert.equal(await page.textContent('#lanDelay'),'—');
    await page.click('[data-action="3"]');
    await page.waitForFunction(()=>packets.filter(p=>p[2]===3).length===2);
    assert.equal(await page.locator('.deck.enabled').count(),0);
    await page.waitForFunction(()=>packets.at(-1)[2]===6);
    assert(await page.evaluate(()=>packets.filter(p=>p[2]===6).every(p=>p.slice(3).every(v=>!v))));
    await page.evaluate(()=>{window.targetFlags=0x5000});
    await page.waitForSelector('.deck.enabled');
    await page.evaluate(()=>{window.targetFlags=0x1000});
    await page.waitForFunction(()=>!document.querySelector('.deck.enabled'));
    await page.evaluate(()=>{window.targetFlags=0x2000});
    await page.waitForFunction(()=>document.querySelector('#state').textContent==='未连接');
    await connect();
    await page.waitForFunction(()=>document.querySelector('#target').textContent.includes('真机'));
    await page.evaluate(()=>{window.packets=[]});
    await hold(3,100);
    assert(await page.evaluate(()=>packets.every(p=>p[2]===0)));
    await hold(3,800);
    await page.waitForFunction(()=>packets.filter(p=>p[2]===3).length===2);
    await page.waitForFunction(()=>document.querySelector('#lock').disabled);
    assert.equal(await page.locator('.deck.enabled').count(),0);
    assert.deepEqual(errors, []);
    console.log('PASS full and partial travel, reconnect, static model, logs, live and latched masks, B1/B2/B3/B4 BLE, sim tap, controller confirmation, calibration, hold/cancel, simultaneous sticks, release, stop, switch and timeout');
} finally {
    await browser.close();
}
