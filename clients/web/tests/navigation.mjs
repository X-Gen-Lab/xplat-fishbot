import assert from 'node:assert/strict';
import {mkdirSync, writeFileSync} from 'node:fs';
import {join} from 'node:path';
import {setTimeout as wait} from 'node:timers/promises';
import {chromium, webkit} from 'playwright';
import {toPixel} from '../src/model.ts';

const url=process.env.FISHBOT_ROS_URL;
const dir=process.env.FISHBOT_WEB_EVIDENCE || 'test-results/ros';
if (!url || !['127.0.0.1','localhost'].includes(new URL(url).hostname))
    throw Error('Requires the isolated virtual ROS gateway URL');
mkdirSync(dir,{recursive:true});
const records=[];
let grid, nav, last;
const errors=[];
async function until(test,label,timeout=10000) {
    const start=Date.now();
    while (Date.now()-start<timeout) {
        if (test()) return;
        await wait(20);
    }
    throw Error('No '+label+' (latest '+nav?.status+' '+last?.state+' '+last?.owner+')');
}
const browser=await (process.env.FISHBOT_WEBKIT ? webkit : chromium).launch();
try {
    const page=await browser.newPage({viewport:{width:1160,height:850},hasTouch:true,locale:'zh-CN'});
    page.setDefaultTimeout(7500);
    page.on('pageerror',e=>errors.push(e.message));
    page.on('websocket', ws => {
        ws.on('framesent',({payload})=>records.push({at:Date.now(),tx:JSON.parse(payload)}));
        ws.on('framereceived',({payload})=>{
            const m=JSON.parse(payload);
            if (m.type==='NAVIGATION') {
                if (m.status!==nav?.status) console.log('Nav2',m.status,m.remaining_m);
                if (m.map!==undefined) grid=m.map;
                nav=m;
            }
            if (m.type==='TELEMETRY' || m.type==='FAULT') last=m;
            if (m.type==='ERROR') console.log('ERROR',m.code);
            records.push({at:Date.now(),rx:{...m,map:undefined}});
        });
    });
    await page.goto(url);
    await until(()=>last?.fresh && last.commissioned && last.stationary && last.owner==='NONE',
        'idle ROS feedback',20000);
    assert.equal(await page.locator('#mode').innerText(),'ROS 2');
    await page.locator('[data-page=device]').tap();
    assert.match(await page.locator('#capabilities').innerText(),/虚拟对象 · 实物未验证/);
    const snap = name => page.screenshot({path:join(dir,name+'.png')});
    await page.locator('[data-page=nav]').tap();
    const idle = () => last?.fresh && last.stationary && last.state==='IDLE' &&
        last.owner==='NONE' && last.disabled && !last.mine && !last.arm_epoch;
    const target = async x => {
        await until(()=>grid && nav?.pose && idle(),'fresh occupancy grid and map pose',20000);
        const canvas=page.locator('#map');
        await canvas.waitFor();
        const rect=await canvas.boundingBox();
        const [u,v] = toPixel(grid,x,0);
        assert.ok(u>0 && u<grid.width && v>0 && v<grid.height);
        await canvas.click({position:{x:rect.width*u/grid.width,y:rect.height*v/grid.height}});
        await page.getByRole('button',{name:'申请控制权',exact:true}).tap();
        await page.getByRole('button',{name:'提交目标',exact:true}).tap();
        await until(()=>nav?.status==='ACTIVE' && last.mine && last.owner==='ROS_NAVIGATION',
            'navigation ownership');
    };
    await target(.77);
    await until(()=>nav.path.length>0,'Nav2 path');
    await snap('nav-active');
    await page.locator('#cancel').tap();
    await until(()=>nav?.status==='CANCELED' && idle(),'cancellation with disabled feedback');
    await snap('nav-canceled');
    console.log('PASS navigation cancellation and release');
    await wait(500);
    await target(.55);
    await until(()=>nav?.status==='SUCCEEDED' && idle(),'success with verified shutdown',60000);
    await snap('nav-result');
    console.log('PASS goal and Nav2 terminal feedback');
    await page.locator('#manual').tap();
    await page.locator('#drive').waitFor();
    assert.equal(await page.locator('#stick').getAttribute('aria-disabled'),'true');
    console.log('PASS manual handoff requires new permission');
    await wait(350);
    await page.getByRole('button',{name:'申请控制权',exact:true}).tap();
    await page.getByRole('button',{name:'申请运动许可',exact:true}).tap();
    await page.locator('#stick[aria-disabled=false]').waitFor();
    const r=await page.locator('#stick').boundingBox();
    await page.mouse.move(r.x+r.width/2,r.y+r.height*.91);
    await page.mouse.down();
    await until(()=>last.mine && last.owner==='MOBILE_WIFI' && last.state==='RUN'
        && last.last_seq>2 && last.twist?.[0]<-.01,'manual intent reaches virtual ROS chassis');
    const from=records.length;
    await page.mouse.up();
    await until(idle,'release returns to confirmed idle');
    await wait(300);
    const released=records.slice(from);
    assert.ok(released.some(e=>e.tx?.type==='RELEASE'));
    assert.ok(released.some(e=>e.rx?.owner==='NONE' && e.rx.disabled));
    assert.ok(!released.some(e=>e.rx?.owner==='ROS_TELEOP'));
    assert.deepEqual(errors,[]);
    console.log('PASS manual ROS drive and no phantom ROS_TELEOP after release');
} finally {
    await browser.close();
    writeFileSync(join(dir,'ros.jsonl'),records.map(m=>JSON.stringify(m)).join('\n')+'\n');
}
