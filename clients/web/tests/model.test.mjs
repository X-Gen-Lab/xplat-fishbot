import {test} from 'node:test';
import assert from 'node:assert/strict';
import {deviceStatus, response, velocity, stamp, toPixel, toMap, validGrid} from '../src/model.ts';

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
