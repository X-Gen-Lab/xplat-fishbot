import {test} from 'node:test';
import assert from 'node:assert/strict';
import {idleChoice, encodePID, samePID, validPID, deviceStatus, dutyAvailable, dutyMatches, response, velocity, stamp, toPixel, toMap, validGrid} from '../src/model.ts';
import {Robot} from '../src/client.ts';

test('late pointerup cannot reset the send watchdog, even before the next tick', t => {
    t.mock.method(performance,'now',()=>4000);
    for (const gap of [104,105,120]) {
        const sent = [];
        const bot = Object.assign(Object.create(Robot.prototype), {
            pending:new Map(), held:true, sentMotion:true, intent:[.311,0,0],
            sequence:10, lastDrive:4000-gap, epoch:11, lease:12, ticket:13, ticketAt:3999,
            resetInputs(){}, update(){}, send(op,data){sent.push({op,...data});}
        });
        Object.defineProperties(bot,{enabled:{value:true},keepControl:{value:true}});
        bot.rest();
        assert.equal(sent.length,1);
        if (gap === 104) {
            assert.deepEqual(sent[0],{op:'DRIVE',lease:12,ticket:13,arm_epoch:11,seq:11,vx:0,vy:0,wz:0});
            assert.equal(bot.restingSeq,11);
        } else {
            assert.equal(sent[0].op,'RELEASE');
            assert.equal(bot.epoch,0);
        }
    }
});

test('only an armed manual AP with a 500 ms deadline tolerates a long gap', t => {
    t.mock.method(performance,'now',()=>4000);
    for (const gap of [105,150,180,250,450,499.99,500,501]) {
        for (const active of [true,false]) {
            const sent = [];
            const bot = Object.assign(Object.create(Robot.prototype), {
                pending:new Map(), held:true, sentMotion:true, intent:[.311,0,0],
                info:{drive_ttl_ms:500}, lastFrame:4000-gap, feedback:{fresh:true},
                sequence:10,lastDrive:4000-gap,epoch:11,lease:12,ticket:13,ticketAt:4000-gap,
                resetInputs(){},update(){},send(op,data){sent.push({op,...data});}
            });
            Object.defineProperties(bot,{localPair:{value:active},keepControl:{value:active},
                enabled:{get(){return this.live;}}});
            assert.equal(bot.live,gap < (active ? 500 : 180));
            bot.rest();
            assert.equal(sent.length,1);
            if (active && gap < 500) {
                assert.equal(sent[0].op,'DRIVE');
                assert.equal(sent[0].vx,0);
                assert.equal(bot.epoch,11);
            } else {
                assert.equal(sent[0].op,'RELEASE');
                assert.equal(bot.epoch,0);
            }
        }
    }
});

test('manual curves stay continuous, monotone and bounded, including assisted diagonals', () => {
    for (const curve of ['fine','balanced','direct']) {
        let last = 0;
        for (let i=0;i<=1000;++i) {
            const v=response(i/1000,0,.9,curve,true)[0];
            assert.ok(v>=last && v-last<.0021 && v<=1);
            if (i<=100) assert.equal(v,0);
            if (i>=900) assert.equal(v,1);
            last=v;
        }
        for(let a=0;a<360;++a) {
            const theta=a*Math.PI/180;
            const p=[Math.cos(theta),Math.sin(theta)];
            const [x,y]=velocity(p,null,true,1,.311,1.582697,true,curve,true);
            assert.ok(Math.hypot(x,y)<=.311 && Math.hypot(x,y)>.310998);
            assert.ok(x*p[1]<=0 && y*p[0]<=0);
        }
        const drive=(x,assist)=>velocity([x,-.8],null,true,1,.311,1.582697,true,curve,assist);
        assert.equal(drive(.04,true)[1],0);
        assert.ok(drive(.04,false)[1]<0);
        assert.deepEqual(drive(.2,true),drive(.2,false));
        assert.deepEqual(velocity([.2,.45],null,true,1,.18,1,false,curve,true),
            velocity([.2,.45],null,true,1,.18,1));
    }
    assert.ok(Math.abs(response(.5,0,.9,'balanced')[0]-.41)<1e-10);
});

test('changing intent, steady heartbeat, zero priority and applied-sequence barrier', t => {
    let time=1000;
    t.mock.method(performance,'now',()=>time);
    const before=globalThis.document;
    try {
        globalThis.document={hidden:false};
        const sent=[];
        const bot=Object.assign(Object.create(Robot.prototype),{
            pending:new Map(),info:{drive_ttl_ms:500,manual:true,commissioned:false},socket:{bufferedAmount:0},
            session:1,lease:2,epoch:3,sequence:0,lastSync:time,lastDrive:time,held:false,
            lastFrame:time,feedback:{fresh:true},intent:[0,0,0],ticket:6,ticketAt:time,
            resetInputs(){},log(){},update(){},onFeedback(){},send(op,m){sent.push([op,m.vx]);}
        });
        Object.defineProperties(bot,{localPair:{value:true},keepControl:{value:true},
            enabled:{value:true},canControl:{value:true}});
        bot.move([.1,0,0]);
        time+=19;bot.move([.2,0,0]);
        assert.equal(sent.length,1);
        time++;bot.move([.3,0,0]);
        assert.deepEqual(sent.at(-1),['DRIVE',.3]);
        time+=47;bot.tick();
        assert.equal(sent.length,2);
        time++;bot.tick();
        assert.equal(sent.length,3);
        bot.pending.set(1,{op:'DRIVE',sent:time});
        time++;bot.move([0,0,0]);
        assert.deepEqual(sent.at(-1),['DRIVE',0]);
        bot.pending.clear();
        time++;bot.move([.08,0,0]);
        const frame={v:1,type:'TELEMETRY',state:'RUN',session:1,manual:true,commissioned:false,
            mine:true,lease:2,arm_epoch:3,fresh:true,disabled:true,write_mask:0};
        bot.receive({...frame,sample_us:1,last_seq:3});
        bot.tick();assert.equal(sent.length,4);
        bot.receive({...frame,sample_us:2,last_seq:4});
        bot.tick();assert.deepEqual(sent.at(-1),['DRIVE',.08]);
        assert.equal(sent.length,5);
    } finally {globalThis.document=before;}
});

test('local full throw and idle choices match the manual AP', () => {
    for (const t of [30,120,300,600]) assert.equal(idleChoice(t),true);
    for (const t of [5,0,30.5,601,'120',null]) assert.equal(idleChoice(t),false);
    const max = (x,y) => velocity([x,y], null,true,1,.311,1.582697,true);
    assert.deepEqual(max(0,-.9), [.311,0,0]);
    assert.deepEqual(max(0,.1), [0,0,0]);
    assert.deepEqual(max(1,0), [0,-.311,0]);
    assert.ok(Math.hypot(...max(.7,.7)) <= .311);
    assert.ok(velocity([0,-.9],null,true,1,.18,1)[0] < .18);
});

test('all three integer gains must be valid and representable without rounding', () => {
    assert.deepEqual(encodePID([3.6, 12, .01]), [360,1200,10]);
    assert.deepEqual(encodePID([.5, 0, 0]), [50,0,0]);
    assert.ok(samePID([400,1600,30],encodePID([4,16,.03])));
    assert.equal(encodePID([3.601,12,.01]),undefined);
    for (const p of [[49,0,0], [50,1601,0], [50,0,31], [50,1], [50,-1,2],
                     [50,1,NaN], [50,1,1.5], null, undefined, '360,1200,10'])
        assert.ok(!validPID(p));
});

test('PID mismatch, including a missing echo, cancels before DRIVE', () => {
    for (const pid of [undefined, [360,1200,0], [360,1200], [360,1200,31]]) {
        const sent = [];
        const bot = Object.assign(Object.create(Robot.prototype), {
            session:1, lease:2, epoch:0, requestedDuty:50, requestedPID:[360,1200,10], armAccepted:true,
            pending:new Map(), feedback:{fresh:true}, lastFrame:performance.now(),
            info:{authenticated:true, commissioned:true, motion:true},
            update(){}, log(){}, resetInputs(){}, onFeedback(){},
            send(op){ sent.push(op); }
        });
        bot.receive({v:1, type:'TELEMETRY', session:1, sample_us:1, fresh:true, pid,
            state:'ARMED', commissioned:true, lease:2, mine:true, faults:0,
            arm_epoch:3, duty_limit_pct:50});
        assert.deepEqual(sent,['RELEASE']);
        assert.equal(bot.epoch,0);
    }
});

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

test('first manual movement follows the zero ACK without another timer, never queues', () => {
    const oldDocument = globalThis.document;
    const oldLocation = globalThis.location;
    const oldPerformance = globalThis.performance;
    try {
        globalThis.document = {hidden:false};
        globalThis.location = {protocol:'http:', host:'192.168.4.1'};
        let t = 500;
        globalThis.performance = {now:()=>t};
        const sent = [];
        const bot = Object.assign(Object.create(Robot.prototype), {
            socket:{bufferedAmount:0}, session:1, lease:2, epoch:3, sequence:0,
            ticket:555, ticketAt:t, lastFrame:t, lastSync:t, lastDrive:t, armedAt:t,
            requestedDuty:80, pending:new Map([[1,{op:'DRIVE',sent:t}]]),
            intent:[0,0,0], held:false, sentMotion:false,
            feedback:{fresh:true,manual:true,mine:true,lease:2,arm_epoch:3,owner:'MOBILE_WIFI',
                state:'RUN',commissioned:false,supply_ready:true,faults:0,duty_limit_pct:80},
            info:{authenticated:true,manual:true,motion:true,commissioned:false,mode:'mobile',
                network:'SoftAP',auth_required:true,mecanum:true,simulated:false,
                navigation:false,configurable:false},
            update(){},log(){},resetInputs(){},send(op,m){sent.push([op,m.vx]);}
        });
        t+=1;
        bot.move([0,0,0]);
        bot.move([.08,0,0]);
        bot.move([.09,0,0]);
        assert.equal(sent.length,0);
        t+=2;
        bot.receive({v:1,id:1,op:'DRIVE',type:'ACK',session:1});
        assert.deepEqual(sent,[['DRIVE',.09]]);
        bot.move([.10,0,0]);
        assert.equal(sent.length,1);
        t+=48;
        bot.tick();
        assert.deepEqual(sent.at(-1),['DRIVE',.10]);
        bot.release();
        bot.move([.16,0,0]);
        assert.equal(sent.length,3);
        assert.equal(sent.at(-1)[0],'RELEASE');
    } finally {
        globalThis.document = oldDocument;
        globalThis.location = oldLocation;
        globalThis.performance = oldPerformance;
    }
});
// Socket backpressure is independent of a board ACK. Use the real sender and
// a controllable byte count so a short local backlog cannot be hidden by ACKs.
function manualSocket(t, run) {
    const before = globalThis.document;
    let clock = 6000;
    t.mock.method(performance, 'now', () => clock);
    try {
        globalThis.document = {hidden:false};
        const sent = [];
        const ws = {bufferedAmount:0, readyState:WebSocket.OPEN, close(){},
            send(raw){sent.push(JSON.parse(raw));}};
        const info = {authenticated:true, manual:true, motion:true, commissioned:false,
            drive_ttl_ms:500, idle_s:120, mode:'mobile'};
        const feedback = {v:1, type:'TELEMETRY', session:1, sample_us:1, fresh:true,
            manual:true, mine:true, lease:2, arm_epoch:3, owner:'MOBILE_WIFI', state:'RUN',
            commissioned:false, supply_ready:true, faults:0, disabled:false, write_mask:15};
        const bot = Object.assign(Object.create(Robot.prototype), {
            socket:ws, session:1, lease:2, epoch:3, sequence:6, request:0, pending:new Map(),
            ticket:5, ticketAt:clock, lastDrive:clock, lastFrame:clock, lastSync:clock,
            info, feedback, age:0, held:true, sentMotion:true, restingSeq:0,
            lastSent:[.08,0,0], intent:[.08,0,0], events:[], message:'',
            onFeedback(){}, onNav(){}, update(){}, resetInputs(){}
        });
        Object.defineProperty(bot,'localPair',{value:true});
        run({bot, ws, sent, feedback, at:ms=>{clock=6000+ms;}});
    } finally {globalThis.document=before;}
}

test('manual backlog coalesces steering without advancing seq, watchdog or sync', t => {
    manualSocket(t,({bot,ws,sent,at})=>{
        bot.lastSync=5000;
        ws.bufferedAmount=1;
        at(20);bot.move([.09,0,0]);
        ws.bufferedAmount=195;
        at(54);bot.move([0,-.2,0]);
        at(175);bot.move([0,0,.34]);
        assert.deepEqual(sent,[]);
        assert.equal(bot.lastDrive,6000);
        assert.equal(bot.sequence,6);
        assert.equal(bot.epoch,3);
        ws.bufferedAmount=0;
        at(178);bot.tick();
        assert.deepEqual(sent.map(m=>[m.type,m.seq,m.vx,m.vy,m.wz]),[['DRIVE',7,0,0,.34]]);
        at(220);bot.move([.1,0,0]);
        assert.equal(sent.length,1);
        bot.receive({v:1,type:'ACK',op:'DRIVE',id:1,ticket:6,session:1});
        assert.equal(sent[1].vx,.1);
    });
});

test('release and dead zone send a single priority zero despite a small backlog', t => {
    manualSocket(t,({bot,ws,sent,at,feedback})=>{
        at(20);bot.move([.15,0,0]);
        ws.bufferedAmount=162;
        at(21);bot.move([0,0,0]);
        bot.rest();bot.rest();
        assert.deepEqual(sent.map(s=>[s.type,s.seq,s.vx]),[['DRIVE',7,.15],['DRIVE',8,0]]);
        assert.equal(bot.epoch,3);
        at(55);bot.move([.25,0,0]);
        for (const id of [1,2]) bot.receive({v:1,type:'ACK',op:'DRIVE',id,ticket:6+id,session:1});
        at(80);bot.tick();
        assert.equal(sent.length,2);
        ws.bufferedAmount=0;
        bot.receive({...feedback,last_seq:7});
        bot.tick();
        assert.ok(sent.every((m,i)=>i===0||m.vx===0));
        bot.receive({...feedback,disabled:true,write_mask:0,last_seq:8});
        for(const id of [...bot.pending.keys()])
            bot.receive({v:1,type:'ACK',op:'DRIVE',id,ticket:6+id,session:1});
        bot.tick();
        assert.equal(sent.at(-1).vx,.25);
        ws.bufferedAmount=512;
        bot.rest();
        assert.equal(sent.at(-1).vx,0);
        assert.equal(sent.at(-1).type,'DRIVE');
        assert.equal(bot.epoch,3);
    });
});

test('manual congestion cannot postpone the 500 ms deadline or resume after it', t => {
    manualSocket(t,({bot,ws,sent,at})=>{
        ws.bufferedAmount=120;
        at(499.999);bot.lastFrame=bot.ticketAt=6499;bot.tick();
        assert.equal(sent.length,0);
        at(500);bot.tick();
        ws.bufferedAmount=0;
        at(530);bot.move([.22,0,0]);bot.tick();
        assert.deepEqual(sent.map(x=>x.type),['RELEASE']);
        assert.equal(bot.epoch,0);
        assert.deepEqual(bot.intent,[0,0,0]);
    });
});

test('first ARM zero can follow a buffered sync, no nonzero is queued',t=>{
    manualSocket(t,({bot,ws,sent,at,feedback})=>{
        Object.assign(bot,{epoch:0,armAccepted:true,held:false,sentMotion:false,
            intent:[0,0,0],lastDrive:0});
        ws.bufferedAmount=72;
        bot.receive({...feedback,state:'ARMED',disabled:true,write_mask:0,last_seq:0});
        at(4);bot.move([.18,0,0]);
        assert.deepEqual(sent.map(x=>[x.type,x.seq,x.vx]),[['DRIVE',1,0]]);
        assert.equal(bot.epoch,3);
    });
});

test('a backlog never delays STOP or relaxes the hard socket limit',t=>{
    manualSocket(t,({bot,ws,sent,at})=>{
        ws.bufferedAmount=80;
        at(30);bot.move([.11,0,0]);
        bot.release(true);
        assert.deepEqual(sent.map(x=>x.type),['STOP']);
        assert.equal(bot.epoch,0);
    });
    manualSocket(t,({bot,ws,sent,at})=>{
        ws.bufferedAmount=513;
        at(52);bot.tick();
        assert.equal(sent.length,0);
        assert.equal(bot.connected,false);
        assert.equal(bot.lease,0);
    });
});

test('diagnostics keep the last DRIVE RTT until disconnect, not across sessions',t=>{
    manualSocket(t,({bot,at})=>{
        bot.rtt=8;
        at(20);bot.move([.14,0,0]);
        at(57);bot.receive({v:1,type:'ACK',op:'DRIVE',id:1,ticket:6,session:1});
        assert.equal(bot.linkRtt,37);
        bot.release();
        at(67);bot.receive({v:1,type:'ACK',op:'RELEASE',id:2,session:1});
        assert.equal(bot.driveRtt,37);
        assert.equal(bot.linkRtt,8);
        bot.close();
        assert.equal(bot.driveRtt,null);
        assert.equal(bot.linkRtt,null);
    });
});

test('legacy drive and exhausted sequence still withdraw without sending motion',t=>{
    for(const legacy of [true,false]) manualSocket(t,({bot,ws,sent,at})=>{
        if(legacy) {delete bot.info.drive_ttl_ms;ws.bufferedAmount=1;}
        else bot.sequence=0xffffffff;
        at(51);bot.tick();
        assert.deepEqual(sent.map(x=>x.type),['RELEASE']);
        assert.equal(bot.epoch,0);
    });
});
