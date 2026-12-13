import {test} from 'node:test';
import assert from 'node:assert/strict';
import {deviceStatus, dutyAvailable, dutyMatches, response, velocity, stamp, toPixel, toMap, validGrid} from '../src/model.ts';
import {Robot} from '../src/client.ts';

test('an unconfirmed ceiling revokes the lease before a first DRIVE', () => {
    // A synthetic local transport and a fresh first armed sample, no browser or timers.
    for (const actual of [undefined, 7, 100]) {
        const sent = [];
        const bot = Object.assign(Object.create(Robot.prototype), {
            session:1, lease:2, epoch:0, requestedDuty:8, armAccepted:true,
            pending:new Map(), feedback:{fresh:true}, lastFrame:performance.now(),
            info:{authenticated:true, commissioned:true, motion:true},
            update(){}, log(){}, resetInputs(){}, onFeedback(){},
            send(op){ sent.push(op); }
        });
        bot.receive({v:1, type:'TELEMETRY', session:1, sample_us:1, fresh:true,
            state:'ARMED', commissioned:true, lease:2, mine:true, faults:0,
            arm_epoch:3, duty_limit_pct:actual});
        assert.deepEqual(sent,['RELEASE']);
        assert.equal(bot.enabled,false);
        assert.equal(bot.epoch,0);
    }
});

test('local uncalibrated drive requires explicit AP mode, pairing and current feedback', () => {
    const info = {manual:true, mode:'mobile', network:'SoftAP', auth_required:true,
        authenticated:true, simulated:false, navigation:false, configurable:false, mecanum:true,
        commissioned:false, motion:true};
    const feedback = {fresh:true, state:'ARMED', manual:true, commissioned:false,
        faults:0, lease:2, mine:true, arm_epoch:3, duty_limit_pct:100, supply_ready:true};
    const bot = Object.assign(Object.create(Robot.prototype), {info, feedback, session:1,
        lease:2, epoch:3, requestedDuty:100, lastFrame:performance.now()});
    globalThis.location = {protocol:'http:', host:'192.168.4.1'};
    try {
        assert.ok(bot.localPair && bot.enabled && !deviceStatus(info,feedback).observe);
        for (const edit of [{mode:'hybrid'},{mode:'ros'},{network:'STA'},{simulated:true},
            {authenticated:false},{manual:false},{motion:false},{navigation:true},{configurable:true}]) {
            bot.info = {...info,...edit};
            assert.equal(bot.enabled,false);
        }
        bot.info = info;
        for (const edit of [{manual:false},{fresh:false},{faults:1},{mine:false},{duty_limit_pct:15},
            {supply_ready:false},{supply_ready:undefined}]) {
            bot.feedback = {...feedback,...edit};
            assert.equal(bot.enabled,false);
        }
        bot.feedback = feedback;
        globalThis.location.host = 'example.invalid';
        assert.equal(bot.enabled,false);
    } finally { delete globalThis.location; }
});

test('manual drive must match the requested ceiling on each armed frame', () => {
    for (const value of [0, 101, null, -1, 1.2, NaN, '7']) assert.equal(dutyAvailable(value),false);
    assert.ok(dutyMatches(1,1) && dutyMatches(15,15) && dutyMatches(undefined,undefined));
    for (const value of [undefined, 0, 6, 8, NaN]) assert.equal(dutyMatches(7,value),false);
});

test('ROS simulation cannot sign hardware, UTC observation has no actions', () => {
    const d = {mode:'ros',simulated:true,commissioned:true,motion:true,navigation:true};
    assert.match(deviceStatus(d,null).status,/虚拟对象/);
    const monitor = deviceStatus({...d,simulated:false,navigation:false,motion:false},null);
    assert.ok(monitor.observe && !monitor.stop && !monitor.unsigned);
    assert.ok(deviceStatus(d,{commissioned:false}).observe);
});
test('dead zone, isolation and circular clipping', () => {
    assert.deepEqual(response(.06,.08),[0,0]);
    assert.deepEqual(response(NaN,1),[0,0]);
    assert.ok(Math.abs(Math.hypot(...response(1,1))-1) < 1e-10);
    assert.ok(response(.5,0)[0] < .5);
});
test('screen axes map to SI intents', () => {
    assert.deepEqual(velocity([0,-1],null,false,.3,.18,1),[.054,0,0]);
    assert.deepEqual(velocity([-1,0],null,false,.6,.18,1),[0,0,.6]);
    assert.deepEqual(velocity([-1,0],1,true,1,.18,1),[0,.18,-1]);
    assert.deepEqual(velocity([1,0],-1,false,1,.18,1),[0,0,1]);
});
test('high-speed oblique input never exceeds the translation envelope', () => {
    for (let i = 0; i < 360; i++) {
        const [x,y] = velocity([Math.sin(i),Math.cos(i)],null,true,1,.18,1);
        assert.ok(Math.hypot(x,y) <= .18);
    }
});
test('controller grant requires matching ownership and feedback', () => {
    const ok = {state:'ARMED',arm_epoch:3,lease:2,fresh:true,commissioned:true,mine:true,faults:0};
    assert.ok(stamp(1,2,3,ok));
    for (const edit of [{lease:4},{fresh:false},{commissioned:false},{mine:false},
        {state:'IDLE'},{arm_epoch:2},{faults:1}]) assert.equal(stamp(1,2,3,{...ok,...edit}),false);
    assert.equal(stamp(0,2,3,ok),false);
});
test('rotated occupancy grid round trip and bounds', () => {
    const grid = {width:3,height:2,resolution:.05,origin:[1,-2,.65],data:[0,0,-1,100,0,98]};
    assert.ok(validGrid(grid));
    assert.equal(validGrid({...grid,data:[]}),false);
    const p = toPixel(grid, ...toMap(grid, .25, .75));
    assert.ok(Math.abs(p[0]-.75)<1e-10 && Math.abs(p[1]-1.5)<1e-10);
});
