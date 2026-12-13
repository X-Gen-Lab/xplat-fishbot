import assert from 'node:assert/strict';
import {mkdirSync, writeFileSync} from 'node:fs';
import {join} from 'node:path';
import {setTimeout as wait} from 'node:timers/promises';
import {chromium, webkit} from 'playwright';

const env = process.env;
const url = env.FISHBOT_URL || 'http://127.0.0.1:8765/';
const dir = env.FISHBOT_WEB_EVIDENCE || 'test-results';
mkdirSync(dir,{recursive:true});
const events = [];
let passed = 0;
const ok = name => { console.log('PASS',name); passed++; };
async function until(test, label, timeout=3500) {
    const limit = Date.now()+timeout;
    while (Date.now() < limit) {
        if (await test()) return;
        await wait(15);
    }
    throw Error('Missing '+label);
}

async function open(browser, name, target, width=390, height=844) {
    const page = await browser.newPage({viewport:{width,height}, locale:'zh-CN',
        isMobile:width<1000, hasTouch:true, colorScheme:'light'});
    const errors = [], frames = [], sent = [];
    page.setDefaultTimeout(4500);
    page.on('pageerror', e => errors.push(e.message));
    page.on('websocket', ws => {
        ws.on('framesent', ({payload}) => {
            const m=JSON.parse(payload);
            if (m.type === 'AUTH' || m.type === 'CONFIG') return;
            sent.push(m);
            events.push({name,at:Date.now(),direction:'tx',message:m});
        });
        ws.on('framereceived', ({payload}) => {
            const m=JSON.parse(payload);
            if (m.type === 'TELEMETRY' || m.type === 'FAULT') frames.push(m);
            events.push({name,at:Date.now(),direction:'rx',message:m.type==='NAVIGATION'
                ? {...m,map:undefined} : m});
        });
    });
    await page.goto(target);
    await until(() => frames.at(-1)?.fresh,'fresh production telemetry');
    const snap = suffix => page.screenshot({path:join(dir,name+'-'+suffix+'.png')});
    const stop = async () => {
        await until(() => {
            const f=frames.at(-1);
            return f.owner==='NONE' && f.disabled && !f.arm_epoch && f.state==='IDLE';
        },'IDLE after verified shutdown');
    };
    const arm = async () => {
        await stop();
        // An individual residual tick can restart the stationary window.
        // Require a continuous run of fresh, parked telemetry before a single tap.
        await until(() => {
            const recent = frames.slice(-5);
            return recent.length === 5 && recent.every(f => f.fresh && f.state==='IDLE'
                && f.stationary && f.disabled && f.owner==='NONE' && !f.arm_epoch);
        },'continuous stationary feedback before claiming');
        await page.getByRole('button',{name:'申请控制权',exact:true}).tap();
        await page.getByRole('button',{name:'申请运动许可',exact:true}).tap();
        await page.locator('#stick[aria-disabled=false]').waitFor();
    };
    return {page,frames,sent,arm,stop,snap,close: async () => {
        await page.close();
        assert.deepEqual(errors,[]);
    }};
}

async function drive(browser,name) {
    const {page,frames,sent,arm,stop,snap,close}=await open(browser,name,url);
    const tap = selector => page.locator(selector).tap();
    const cdp = name==='chromium' ? await page.context().newCDPSession(page) : null;
    const joystick = async () => {
        const r=await page.locator('#stick').boundingBox();
        return {x:r.x+r.width/2,y:r.y+r.height/2,r:r.width/2};
    };
    await until(() => page.locator('#rtt').innerText().then(s => !s.startsWith('—')),'TIME_SYNC');
    assert.equal(await page.locator('[data-model=omni]').getAttribute('aria-pressed'),'true');
    await snap('portrait');
    await tap('[data-model=diff]');
    assert.equal(await page.locator('[data-model=diff]').getAttribute('aria-pressed'),'true');
    for (const [width,height] of [[844,390],[320,568],[390,844]]) {
        await page.setViewportSize({width,height});
        await wait(120);
        const answer = await page.evaluate(() => {
            const box = document.querySelector('#stop-button').getBoundingClientRect();
            const nav = document.querySelector('nav').getBoundingClientRect();
            return [document.documentElement.scrollWidth <= innerWidth,
                box.bottom <= (nav.y>0 ? nav.y : innerHeight)+1];
        });
        assert.deepEqual(answer,[true,true],width+' x '+height);
        if (width!==390) await snap('viewport-'+width);
    }
    ok(name+' portrait, landscape, small screen');
    await tap('[data-page=options]');
    assert.equal(await page.locator('#duty-scale').getAttribute('max'),'100');
    await page.locator('#speed-scale').fill('42');
    await page.locator('#duty-scale').fill('62');
    assert.match(await page.locator('#speed-hint').innerText(),/7\.6 cm\/s/);
    assert.equal(await page.locator('#duty-pct').innerText(),'62%');
    assert.ok(!sent.some(m=>['CLAIM_CONTROL','ARM','DRIVE'].includes(m.type)));
    await tap('[data-page=drive]');
    await arm();
    assert.equal(sent.find(m=>m.type==='ARM').duty_pct,62);
    assert.equal(frames.at(-1).duty_limit_pct,62);
    ok(name+' custom speed and 62% ceiling confirmed by C worker');
    const a=await joystick();
    if (cdp) {
        const tp = (x,y,id=1) => ({x,y,id});
        const touch = (type, ...touchPoints) => cdp.send('Input.dispatchTouchEvent',{type,touchPoints});
        await touch('touchStart',tp(a.x,a.y));
        await touch('touchMove',tp(a.x,a.y-.9*a.r));
        await until(() => frames.at(-1)?.twist?.[0]>.015,'touch drives plant');
        const frame=frames.at(-1);
        assert.equal(frame.mine,true);
        assert.equal(frame.state,'RUN');
        assert.ok(frame.last_seq>0 && frame.pose[0]>0);
        assert.ok(frame.target.every(v => v>0));
        assert.ok(frame.wheel.some(v => v>0));
        const firstDrive = sent.filter(m => m.type==='DRIVE').length;
        await touch('touchStart',tp(a.x,a.y-.9*a.r),tp(a.x,a.y+.8*a.r,2));
        await wait(100);
        const drives = sent.filter(m => m.type==='DRIVE');
        assert.ok(drives.length>firstDrive && drives.at(-1).vx>0);
        await touch('touchEnd');
        await until(() => sent.some(m => m.type==='RELEASE'),'actual release frame');
        await stop();
        ok('Chromium real touch move, pointer isolation, release to idle');
        await arm();
        await touch('touchStart',tp(a.x,a.y+.88*a.r));
        await until(() => frames.at(-1)?.twist?.[0]<-.01,'reverse');
        await touch('touchCancel');
        await stop();
        ok('Chromium reverse, touchCancel');
    } else {
        await page.touchscreen.tap(a.x,a.y+.8*a.r);
        await stop();
        await arm();
        await page.mouse.move(a.x,a.y-.9*a.r);
        await page.mouse.down();
        await until(() => frames.at(-1)?.twist?.[0]>.01,'pointer drive');
        assert.ok(sent.filter(m=>m.type==='DRIVE').at(-1).vx>0);
        await page.mouse.up();
        await stop();
        ok('WebKit touch release and continuous pointer');
    }
    assert.ok(sent.some(m=>m.type==='RELEASE'));
    assert.equal(await page.locator('[data-model=diff]').getAttribute('aria-pressed'),'true');
    await tap('[data-model="omni"]');
    assert.equal(await page.locator('[data-model=omni]').getAttribute('aria-pressed'),'true');
    await tap('[data-ratio="0.6"]');
    await arm();
    await page.mouse.move(a.x-.9*a.r,a.y); await page.mouse.down();
    await until(() => frames.at(-1)?.twist?.[1]>.022,'mecanum lateral');
    await page.evaluate(() => window.dispatchEvent(new Event('blur')));
    await page.mouse.up();
    await stop();
    ok(name+' mecanum lateral, blur revocation');
    await arm();
    const r = await page.locator('#turn').boundingBox();
    await page.mouse.move(r.x+8,r.y+10); await page.mouse.down();
    await until(() => frames.at(-1)?.twist?.[2]>.05,'independent rotation');
    await page.getByRole('button',{name:'软件停止'}).tap();
    await until(() => sent.some(m=>m.type==='STOP'),'independent software stop');
    await page.mouse.up();
    await stop();
    assert.ok(sent.some(m=>m.type==='STOP'));
    ok(name+' independent rotation, software stop');
    await tap('[data-page=readings]');
    await page.locator('#sensors').getByText('超声波 m').waitFor();
    assert.ok((await page.locator('#sensors').innerText()).includes('未标定'));
    await snap('monitor');
    await tap('[data-page=nav]');
    await page.locator('#nav-none').waitFor();
    await tap('[data-page=options]');
    await tap('#reset-drive');
    assert.equal(await page.locator('#speed-pct').innerText(),'30%');
    assert.equal(await page.locator('#duty-pct').innerText(),'100%');
    await tap('#theme');
    await wait(200);
    await snap('settings');
    const downloaded=page.waitForEvent('download');
    await tap('#export');
    assert.equal((await downloaded).suggestedFilename(),'fishbot-diagnostics.json');
    await tap('[data-page=device]');
    const prev=frames.at(-1).session;
    await tap('#connect');
    await page.getByRole('button',{name:'重新连接'}).tap();
    await until(() => frames.at(-1).session!==prev,'new session');
    assert.equal(frames.at(-1).owner,'NONE');
    assert.equal(frames.at(-1).arm_epoch,0);
    ok(name+' monitor, local capability, diagnostics and reconnect');
    await close();
}

async function desktop(browser) {
    const a=await open(browser,'desktop',url,1366,900);
    await until(() => a.page.locator('#rtt').innerText().then(s=>!s.startsWith('—')),'desktop RTT');
    await a.snap('light');
    await a.page.locator('#theme').click();
    await a.snap('dark');
    const b=await open(browser,'observer',url);
    await a.arm();
    await until(() => b.frames.at(-1).owner==='MOBILE_WIFI','remote owner');
    assert.equal(b.frames.at(-1).mine,false);
    assert.equal(b.frames.at(-1).lease,0);
    assert.ok(await b.page.locator('#claim').isDisabled());
    await b.page.locator('#stop-button').click();
    await a.stop();
    await b.close();
    await a.arm();
    const prev=a.frames.at(-1).session;
    await a.page.reload();
    await until(() => a.frames.at(-1).session!==prev,'new session after pagehide');
    await a.stop();
    await a.close();
    ok('desktop, dual client isolation, pagehide');
}

async function modes(browser) {
    if (env.FISHBOT_OBSERVE_URL) {
        const a=await open(browser,'observe',env.FISHBOT_OBSERVE_URL);
        await a.page.locator('#observe').waitFor();
        const label=await a.page.locator('#observe').innerText();
        for (const tag of ['OBSERVE ONLY','Hardware not commissioned','Motion prohibited'])
            assert.ok(label.includes(tag));
        assert.ok(await a.page.locator('#claim').isDisabled());
        const r=await a.page.locator('#stick').boundingBox();
        await a.page.touchscreen.tap(r.x+r.width/2,r.y+14);
        assert.ok(!a.sent.some(m=>['CLAIM_CONTROL','ARM','DRIVE'].includes(m.type)));
        await a.snap('protected');
        await a.page.locator('[data-page=options]').tap();
        await a.page.locator('#duty-scale').fill('64');
        await a.page.locator('#speed-scale').fill('81');
        assert.match(await a.page.locator('#drive-prefs').innerText(),/只读/);
        assert.ok(!a.sent.some(m=>['CLAIM_CONTROL','ARM','DRIVE'].includes(m.type)));
        await a.snap('settings');
        await a.page.locator('[data-page=readings]').tap();
        await a.page.locator('#mapping').waitFor();
        assert.deepEqual(await a.page.locator('.plot b').allTextContents(),['M1','M2','M3','M4']);
        await a.snap('sockets');
        await a.close();
        ok('observe-only control interlock');
    }
    if (env.FISHBOT_FAULT_URL) {
        const a=await open(browser,'fault',env.FISHBOT_FAULT_URL);
        if (!a.frames.at(-1).faults) {
            await a.page.getByRole('button',{name:'申请控制权',exact:true}).tap();
            await a.page.getByRole('button',{name:'申请运动许可',exact:true}).tap();
            const r = await a.page.locator('#stick').boundingBox();
            await a.page.mouse.move(r.x+r.width/2,r.y+10);
            await a.page.mouse.down();
        }
        await a.page.locator('#fault').waitFor();
        assert.equal(a.frames.at(-1).state,'FAULT');
        assert.ok(await a.page.locator('#claim').isDisabled());
        await a.snap('latched');
        await a.close();
        ok('latched fault feedback');
    }
    if (env.FISHBOT_SENSORS_URL) {
        const a=await open(browser,'sensors',env.FISHBOT_SENSORS_URL);
        await a.page.locator('[data-page=readings]').tap();
        assert.ok(a.frames.at(-1).range_m===null && a.frames.at(-1).gyro===null);
        assert.equal(await a.page.locator('#sensors dd').first().innerText(),'—');
        await a.close();
        ok('invalid virtual sensors');
    }
    if (env.FISHBOT_DIFF_URL) {
        const a=await open(browser,'differential',env.FISHBOT_DIFF_URL);
        assert.ok(await a.page.locator('[data-model=omni]').isDisabled());
        assert.equal(await a.page.locator('[data-model=diff]').getAttribute('aria-pressed'),'true');
        await a.arm();
        const r=await a.page.locator('#stick').boundingBox();
        await a.page.mouse.move(r.x+r.width*.28,r.y+r.height*.16);
        await a.page.mouse.down();
        await until(() => a.frames.at(-1)?.twist?.[2]>.02 && a.frames.at(-1)?.twist?.[0]>.005,
            'differential arc');
        assert.equal(a.sent.filter(m=>m.type==='DRIVE').at(-1).vy,0);
        await a.page.mouse.up();
        await a.stop();
        await a.close();
        ok('virtual differential arc');
    }
}
try {
    for (const engine of [chromium,webkit]) {
        const browser=await engine.launch();
        try {
            await drive(browser,engine.name());
            if (engine===chromium) {
                await desktop(browser);
                await modes(browser);
            }
        } finally { await browser.close(); }
    }
    console.log('PASS',passed,'browser scenarios');
} finally {
    writeFileSync(join(dir,'frames.jsonl'),events.map(m=>JSON.stringify(m)).join('\n')+'\n');
}
