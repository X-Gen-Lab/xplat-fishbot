import {Tuning} from './tuning.ts';
import {Robot} from './client.ts';
import {Chart, disable, el, monitor, num, reasons, record, rows, text, wheels} from './display.ts';
import {deviceStatus, dutyAvailable, idleChoice, isCurve, response, velocity} from './model.ts';
import type {Curve, Point, Vector} from './model.ts';

const chart = new Chart();
const bot = new Robot(render, clearPointers, f => { record(f); tuning.capture(f); }, n => chart.receive(n));
const tuning = new Tuning(bot, openPage);
const pageButtons = document.querySelectorAll<HTMLButtonElement>('[data-page]');
const speedButtons = document.querySelectorAll<HTMLButtonElement>('[data-ratio]');
const curves = document.querySelectorAll<HTMLButtonElement>('[data-curve]');
const modelButtons = document.querySelectorAll<HTMLButtonElement>('[data-model]');
const field = (name:string) => el<HTMLInputElement>(name);
const theme = matchMedia('(prefers-color-scheme: dark)');
let page = 'drive';
let ratio = .3;
let idleSeconds = 120;
let curve: Curve = 'balanced';
let align = true;
let duty: number | undefined;
let profile = '';
let temporary = false;
function preferences() {
    const info = bot.info;
    const key = info ? 'fishbot.drive.' + JSON.stringify([info.mode, info.name, info.max_duty_pct]) : '';
    if (key === profile) return;
    profile = key;
    ratio = .3;
    curve = 'balanced';
    align = true;
    idleSeconds = info?.idle_s ?? 120;
    duty = info?.max_duty_pct;
    temporary = false;
    if (!info) return;
    try {
        const saved = JSON.parse(localStorage.getItem(key) || 'null');
        if (!saved || !dutyAvailable(saved.speed)) return;
        if (duty !== undefined) {
            if (!dutyAvailable(saved.duty) || saved.duty > duty) return;
            duty = saved.duty;
        }
        ratio = saved.speed / 100;
        if (idleChoice(saved.idleSeconds)) idleSeconds = saved.idleSeconds;
        if (isCurve(saved.curve)) curve = saved.curve;
        if (typeof saved.align === 'boolean') align = saved.align;
    } catch { temporary = true; }
}
function locked() {
    return !bot.info || !!bot.lease || bot.waiting('CLAIM_CONTROL') || bot.waiting('ARM');
}
function tune(speed: number, cap: number | undefined, idle = idleSeconds) {
    if (locked() && !(bot.canShift && cap === duty && idle === idleSeconds)) return;
    if (!dutyAvailable(speed) || !idleChoice(idle)) return;
    const max = bot.info?.max_duty_pct;
    if (max === undefined ? cap !== undefined : !dutyAvailable(cap) || cap > max) return;
    ratio = speed / 100;
    duty = cap;
    idleSeconds = idle;
    try { localStorage.setItem(profile, JSON.stringify({speed, duty, idleSeconds, curve, align})); temporary = false; }
    catch { temporary = true; }
    render();
}
field('speed-scale').oninput = () => tune(field('speed-scale').valueAsNumber, duty);
field('duty-scale').oninput = () => tune(Math.round(ratio * 100), field('duty-scale').valueAsNumber);
el('reset-drive').onclick = () => {
    if (locked()) return;
    curve = 'balanced';
    align = true;
    tune(30, bot.info?.max_duty_pct, bot.info?.idle_s ?? 120);
};
for (const b of curves) b.onclick = () => {
    if (locked() || !bot.keepControl || !isCurve(b.dataset.curve)) return;
    curve = b.dataset.curve;
    tune(Math.round(ratio*100),duty);
};
field('axis-assist').onchange = () => {
    if (locked() || !bot.keepControl) return;
    align = field('axis-assist').checked;
    tune(Math.round(ratio*100),duty);
};
let lastPreview = '';
function previewCurve(linear: number) {
    for (const b of curves) {
        b.disabled = locked();
        b.setAttribute('aria-pressed',String(curve === b.dataset.curve));
    }
    field('axis-assist').disabled = locked();
    field('axis-assist').checked = align;
    const key = [curve,linear,ratio].join('/');
    if (key === lastPreview) return;
    lastPreview = key;
    const gain = (r:number) => response(r,0,.9,curve)[0];
    const path = Array.from({length:51},(_,i) => (i ? 'L' : 'M')+(1+106*i/50).toFixed(1)
        +' '+(53-52*gain(i/50)).toFixed(2)).join(' ');
    el('gain-line').setAttribute('d',path);
    el('midpoint').setAttribute('cy',String(53-52*gain(.5)));
    text('half-speed','半杆 ' + (linear * ratio * gain(.5)*100).toFixed(1) + ' cm/s');
    text('curve-help',{fine:'原曲线，方便小幅微调',balanced:'轻推细调，中段提速更快',direct:'出死区后线性提速'}[curve]);
}
field('idle-limit').onchange = () => tune(Math.round(ratio * 100), duty, Number(field('idle-limit').value));
el('maximum').onclick = () => tune(100, bot.info?.max_duty_pct);
let omniChoice: boolean | undefined;
const useOmni = () => !!bot.info?.mecanum && (omniChoice ?? true);
let stick: Point = [0,0], turn: number | null = null;
const pointers = new Map<string,{id:number, rect:DOMRect}>();
let painting = 0;
function clearPointers() {
    if (painting) cancelAnimationFrame(painting);
    painting = 0;
    pointers.clear();
    stick = [0,0]; turn = null;
    el('knob').style.transform = el('turn-knob').style.transform = '';
    el('trace').style.transform = 'scaleX(0)';
    text('strength','');
    el('stick').classList.remove('pushed');
    el('turn').classList.remove('pushed');
}

// Paint only the latest touch. Sending, cancellation and release never wait for a paint.
function paintPointer() {
    painting = 0;
    if (!pointers.size || !bot.enabled) return;
    const local = bot.keepControl;
    const r = Math.hypot(...stick);
    const travel = local ? Math.min(1,r/.90) : r;
    const scale = r ? 110*travel/r : 0;
    el('knob').style.transform = 'translate3d('+stick[0]*scale+'%,'+stick[1]*scale+'%,0)';
    const amount = local ? response(r,0,.90,curve)[0] : 0;
    el('stick').classList.toggle('pushed',amount > 0);
    text('strength',amount ? Math.round(100*amount)+'%' : '');
    el('trace').style.transform = 'rotate('+Math.atan2(stick[1],stick[0])+'rad) scaleX('+(amount ? travel : 0)+')';
    const yaw = pointers.get('turn');
    if (yaw && turn !== null) {
        const x = Math.max(-1,Math.min(1,turn / (local ? .90 : 1)));
        el('turn-knob').style.transform = 'translate3d('+x*(yaw.rect.width/2-24)+'px,0,0)';
        el('turn').classList.toggle('pushed',Math.abs(turn) > .10);
    }
    showVelocity('intent',bot.intent);
}
for (const key of ['stick', 'turn']) {
    const pad = el(key);
    const move = (event: PointerEvent) => {
        const active = pointers.get(key);
        if (!active || active.id !== event.pointerId || !bot.enabled || !bot.info) return;
        const rect = active.rect;
        const x = 2 * (event.clientX - rect.left) / rect.width - 1;
        const y = 2 * (event.clientY - rect.top) / rect.height - 1;
        if (key === 'stick') {
            const d = Math.max(1, Math.hypot(x,y));
            stick = [x/d, y/d];
        } else turn = Math.min(1, Math.max(-1,x));
        bot.move(velocity(stick,turn,useOmni(),ratio,bot.info.linear,bot.info.yaw,
                          bot.keepControl,curve,align));
        if (!painting && pointers.size) painting = requestAnimationFrame(paintPointer);
    };
    const end = (event:PointerEvent) => {
        if (pointers.get(key)?.id !== event.pointerId) return;
        if (event.type === 'pointerup') bot.rest();
        else bot.release();
    };
    pad.onpointerdown = e => {
        if (page !== 'drive' || !bot.enabled || e.button !== 0 || pointers.has(key)) return;
        e.preventDefault();
        try { pad.setPointerCapture(e.pointerId); }
        catch { bot.release(); return; }
        const rect = pad.getBoundingClientRect();
        if (!rect.width || !rect.height) return bot.release();
        pointers.set(key,{id:e.pointerId,rect});
        move(e);
    };
    pad.onpointermove = move;
    pad.onpointerup = pad.onpointercancel = pad.onlostpointercapture = end;
    pad.oncontextmenu = e => e.preventDefault();
}
for (const event of ['scroll','resize']) {
    window.addEventListener(event,() => { if (pointers.size) bot.release(); },{passive:true});
}

function openPage(next:string) {
    if (page === next) return;
    bot.release();
    chart.goal = null;
    page = next;
    for (const b of pageButtons) {
        const selected = b.dataset.page === next;
        el(b.dataset.page!).hidden = !selected;
        if (selected) b.setAttribute('aria-current','page');
        else b.removeAttribute('aria-current');
    }
    field('password').value = field('key').value = '';
    window.scrollTo(0,0);
    render();
}
for (const b of pageButtons) b.onclick = () => openPage(b.dataset.page!);
for (const b of speedButtons) b.onclick = () => tune(Number(b.dataset.ratio) * 100, duty);
for (const b of modelButtons) b.onclick = () => { omniChoice = b.dataset.model === 'omni'; render(); };
el('connection').onclick = () => openPage('device');
el('connect').onclick = () => {
    if (bot.connected) {
        bot.release();
        bot.close();
    } else bot.connect();
};
el('claim').onclick = () => {
    if (!bot.connected || !bot.authorized) openPage('device');
    else if (bot.canArm) bot.arm(duty, tuning.choice);
    else if (bot.lease) bot.release();
    else bot.claim(idleSeconds);
};
for (const id of ['stop-button','nav-stop']) {
    // Stop on contact even if another pointer is still holding a joystick.
    el(id).onpointerdown = e => {
        if (e.button === 0) bot.release(true);
    };
    el(id).onclick = e => { if (!e.detail) bot.release(true); };
}
el('manual').onclick = () => openPage('drive');
el('cancel').onclick = () => bot.release();
el('map').onclick = e => {
    if (!bot.navigating && !bot.waiting('NAV_GOAL')) chart.select(e);
    render();
};
el('goal').onclick = () => {
    if (!bot.lease) bot.claim();
    else if (chart.available && chart.goal && field('heading').reportValidity()
        && Number.isFinite(field('heading').valueAsNumber)) {
        bot.goal(...chart.goal,field('heading').valueAsNumber * Math.PI / 180);
    }
};
function supported(s:string) {
    return /^[ -~]+$/.test(s) && !s.includes('"') && !s.includes(String.fromCharCode(92));
}
el('pair').onsubmit = e => {
    e.preventDefault();
    const key = field('key').value;
    field('key').value = '';
    if (bot.localPair) {
        if (/^[0-9]{8}$/.test(key)) bot.auth(key);
        else bot.warn('请输入车板屏幕上的 8 位数字');
    } else if (!supported(key) || key.length < 16) bot.warn('请输入 16 到 64 位有效配对密钥');
    else bot.auth(key);
};
field('network').onchange = () => {
    const ap = field('network').value === 'ap';
    field('ssid').value = ap ? bot.info?.name || '' : '';
    field('ssid').readOnly = ap;
    field('password').value = '';
};
el('wifi').onsubmit = e => {
    e.preventDefault();
    const ssid = field('ssid').value, key = field('password').value;
    field('password').value = '';
    if (!supported(key) || !supported(ssid))
        bot.warn('网络名称与密码仅支持可打印 ASCII，不含反斜线和双引号');
    else bot.configure(field('network').value,ssid,key);
};
el('export').onclick = () => {
    const {info,feedback,rtt,events,rejected} = bot;
    const diagnostics = {device:info && {name:info.name,firmware:info.firmware,mode:info.mode},
        feedback:feedback && {...feedback,session:undefined,lease:undefined,ticket:undefined,
                               fresh:bot.live, age_ms:Math.round(bot.age)},
        rtt,driveRtt:bot.driveRtt,rejected,events,at:new Date().toISOString()};
    const a = document.createElement('a');
    a.href = URL.createObjectURL(new Blob([JSON.stringify(diagnostics,null,2)],{type:'application/json'}));
    a.download = 'fishbot-diagnostics.json';
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href),10000);
};
function appearance(value:string) {
    const dark = value === 'dark' || value === 'auto' && theme.matches;
    document.documentElement.dataset.theme = dark ? 'dark' : 'light';
    field('appearance').value = value;
    el('theme').querySelector('use')!.setAttribute('href',dark ? '#sun' : '#moon');
    document.querySelector('meta[name="theme-color"]')!.setAttribute('content',dark ? '#0f1d23' : '#eef3f4');
    try { localStorage.setItem('fishbot.theme',value); } catch { /* private browsing */ }
}
el('theme').onclick = () => appearance(document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark');
field('appearance').onchange = () => appearance(field('appearance').value);
theme.onchange = () => appearance(field('appearance').value);
let preferred = 'auto';
try { preferred = localStorage.getItem('fishbot.theme') || preferred; } catch { /* optional */ }
appearance(preferred);

function showVelocity(id:string, v?: Vector | null) {
    el(id).querySelectorAll('b').forEach((b,i) => {
        const value = v?.[i];
        const next = bot.keepControl && value != null ? num(i<2 ? value*100 : value,i<2 ? 1 : 2) : num(value);
        if (b.textContent !== next) b.textContent = next;
    });
}
function render() {
    preferences();
    tuning.render(page);
    const {info:d, frame:f, lease, enabled, authorized, connected} = bot;
    const mode = d && ({host:'虚拟底盘',mobile:'Wi-Fi',hybrid:'混合模式',ros:'ROS 2'})[d.mode];
    if (!d) omniChoice = undefined;
    if (!d) field('password').value = field('key').value = '';
    const {observe, unsigned, stop, status} = deviceStatus(d,f);
    text('observe-reason',unsigned ? 'Hardware not commissioned' : 'Read-only connection');
    el('connection').classList.toggle('live',bot.live);
    text('online', bot.linking ? '连接中' : !connected ? '未连接' : bot.live ? '已连接' : '等待反馈');
    text('name',d?.name || 'FishBot');
    text('mode',bot.localPair ? '现场手动 · 未标定' : mode);
    const rtt = bot.linkRtt;
    text('rtt',rtt == null || !bot.live ? '— ms' : rtt + ' ms');
    el('rtt').classList.toggle('delayed',bot.live && rtt != null && rtt >= 100);
    const local = bot.keepControl;
    const starting = f?.disabled && bot.intent.some(Boolean);
    // During a reversal all four writes can succeed with zero duty.
    const output = f?.duty?.length === 4 && f.duty.every(Number.isFinite)
        ? (f.duty.some(Boolean) ? '驱动中' : '零输出') : '控制中';
    const statusText = local && f && enabled ? bot.centering ? '回中确认' : starting ? '待反馈' :
        f.disabled ? (f.stationary ? '可推杆' : '滑行中') : output : null;
    text('state',statusText || f?.state || (d ? 'STALE' : '—'));
    el('state').className = f?.faults ? 'fault' : bot.live ? 'active' : '';
    el('observe').hidden = !observe;
    el('message').hidden = !bot.message;
    text('message',bot.message);
    const failed = bot.feedback?.faults;
    el('fault').hidden = !failed;
    if (failed) {
        const fault = bot.feedback!;
        const detail = fault.reason === 8 && fault.stall
            ? 'F008 · M'+fault.failed_wheel+' · '+num(fault.stall.pwm_pct,1)+'% · '
                +fault.stall.ms+' ms 无同向反馈 · '+num(fault.stall.input_v,2)+' V'
            : reasons[fault.reason] || fault.reason;
        text('fault','锁存故障 · ' + detail + ' · ' + (f?.disabled ? '软件关断已确认' : '关断未确认'));
    }
    const maxSpeed = d ? (d.linear * 100).toFixed(1) + ' cm/s' : '—';
    const chosen = d ? (d.linear * ratio * 100).toFixed(1) + ' cm/s' : '—';
    const countdown = f?.mine && f.idle_left_s ? ' · 剩 ' + f.idle_left_s + ' 秒' : '';
    disable('stop-button',!authorized || !stop);
    disable('nav-stop',!authorized || !stop);

    if (page === 'drive') {
        el('drive').classList.toggle('manual-drive',local);
        el('si-head').hidden = local;
        el('manual-head').hidden = !local;
        for (const b of speedButtons) {
            b.disabled = locked() && !bot.canShift;
            b.setAttribute('aria-pressed',String(ratio === Number(b.dataset.ratio)));
        }
        for (const b of modelButtons) {
            b.disabled = !!lease || (b.dataset.model === 'omni' && !d?.mecanum);
            b.setAttribute('aria-pressed',String(useOmni() === (b.dataset.model === 'omni')));
        }
        for (const key of ['turn','stick']) el(key).setAttribute('aria-disabled',String(!enabled));
        text('cycle', f && (f.manual ? '估算轮速' : '轮速') + ' m/s · #' + f.cycle);
        wheels(f);
        showVelocity('intent',f && !observe && (enabled || f.owner === 'NONE') ? bot.intent : null);
        showVelocity('actual',f?.twist);
        const owner = f ? (f.mine ? '本机持有控制权' : f.owner === 'NONE' ? '控制权空闲' : '控制方 '+f.owner) : '控制权未知';
        text('owner',enabled && tuning.choice ? '本机控制 · PID ' + tuning.group + ' 已确认' : owner);
        const powerMissing = f?.manual && !f.supply_ready;
        const voltage = f?.battery_v == null ? '电压未知' : num(f.battery_v,2)+' V';
        const waitingWheels = [1,2,3,4].filter(i => (f?.no_progress || 0) & (1 << (i-1)))
            .map(i => 'M'+i).join(' ');
        text('disabled',!f ? '关断状态未知' : powerMissing && f.disabled ? voltage+' · 未就绪' :
            f.disabled ? '软件关断已确认' :
            enabled && f.duty_limit_pct ? '占空比上限 ' + f.duty_limit_pct + '%' : '软件关断未确认');
        const waiting = bot.waiting('ARM') || bot.waiting('CLAIM_CONTROL') || bot.waiting('RELEASE')
            || (!!lease && !bot.canArm && !enabled);
        const needsAuth = d && !authorized && !observe;
        text('claim',!connected ? '连接设备' : needsAuth ? '前往认证' : observe ? '仅可观测' :
            powerMissing && !lease ? '等待电机供电' :
            waiting ? '等待确认' : bot.canArm ? '申请运动许可' : lease ? '释放控制权' : '申请控制权');
        disable('claim',connected && !needsAuth && (waiting || !lease && !bot.canClaim));
        text('guidance', !f ? '等待有效反馈' : observe ? (unsigned ? '硬件未签收，禁止运动' : '只读连接，禁止运动') :
            f.faults ? '故障锁存，禁止远程解除' :
            powerMissing ? voltage+' · 请检查底盘电池与独立开关' :
            waitingWheels ? waitingWheels+' 无同向反馈，请松手检查' :
            needsAuth && bot.localPair ? '点击前往认证，输入车板屏幕上的 8 位配对码' :
            local && enabled && bot.centering ? '正在确认零速 · 满杆 ' + chosen :
            local && enabled && starting ? '等待底盘反馈 · 满杆 ' + chosen :
            bot.keepControl && enabled ? (f.disabled ? '可推杆' + countdown : '松手停车，保留控制权') +
                ' · 满杆 ' + chosen + (duty !== 100 ? ' · 上限 ' + duty + '%' : '') :
            bot.keepControl && bot.canArm ? '请申请运动许可' + countdown :
            enabled ? '松手即撤销许可 · 软件停止不能替代急停' :
            f.mine ? '等待底盘确认后再推摇杆' :
            f.owner !== 'NONE' ? '控制权已占用' : !f.stationary ? '等待静止与关断确认' :
            bot.keepControl ? '满杆 ' + chosen + ' · 先申请控制权，再申请运动许可' :
            '速度 ' + Math.round(ratio * 100) + '% · 先申请控制权，再申请运动许可');
    } else if (page === 'device') {
        text('connect',connected ? '断开连接' : '重新连接');
        rows('device-info',{'设备名称':d?.name,'地址':location.host,'运行模式':mode,
            '网络':d?.network,'版本':d?.firmware,'移动协议':d && 'v1',
            '通道':d && (bot.localPair ? 'WS · 热点直连，应用层未加密' :
                location.protocol === 'https:' ? 'WSS' : 'WS · 隔离开发')});
        rows('capabilities',{'控制方式':d && (d.mecanum ? '差速映射、麦轮' : '差速'),
            '地图服务':d && (d.navigation ? '支持' : '不支持'),
            '软件验证':'未取得放行结论',
            '硬件签收':status,
            '认证':d && (authorized ? d.auth_required ? '已认证' : '回环会话' : '未认证')});
        el('pair').hidden = !d || authorized || (!bot.secure && !bot.localPair);
        text('key-label',bot.localPair ? '车板配对码' : '设备配对密钥');
        field('key').inputMode = bot.localPair ? 'numeric' : 'text';
        field('key').maxLength = bot.localPair ? 8 : 64;
        text('auth-hint', bot.localPair ? (authorized ? '已配对。返回控制页申请控制权。' :
            '输入车板小屏 PIN 页的 8 位数字。配对成功后会换码。') :
            d?.manual ? '请在专用热点下打开 http://192.168.4.1/ 配对。' :
            d && !authorized && !bot.secure ? '请使用已建立信任的 HTTPS 页面进行认证。' :
            '连接与认证不会自动获得运动许可。');
    } else if (page === 'readings') {
        wheels(f);
        monitor(f,bot.age,bot.rtt,d?.linear || 0);
    } else if (page === 'nav') {
        el('nav-none').hidden = !!d?.navigation;
        el('nav-work').hidden = !d?.navigation;
        if (d?.navigation) {
            chart.paint();
            text('goal',lease ? '提交目标' : '申请控制权');
            disable('goal',!chart.available || (!lease ? !bot.canClaim : !chart.goal || !bot.canArm));
            disable('cancel',!lease || bot.waiting('NAV_CANCEL'));
        } else text('nav-status','不可用');
    } else if (page === 'options') {
        const speed = Math.round(ratio * 100);
        field('speed-scale').value = String(speed);
        text('speed-pct',speed + '%');
        text('speed-hint',d ? '满推目标 ' + (d.linear * ratio * 100).toFixed(1) + ' cm/s · 转向 '
            + (d.yaw * ratio).toFixed(2) + ' rad/s' : '等待设备报告速度范围');
        el('local-settings').hidden = !bot.keepControl;
        if (bot.keepControl && d) previewCurve(d.linear);
        field('idle-limit').value = String(idleSeconds);
        text('maximum','设为最高 ' + maxSpeed + ' · 占空比 ' + d?.max_duty_pct + '%');
        text('lease-help',bot.keepControl ?
            '松手停车并保留控制权。重新推杆即可起步。空闲到期、切页、失焦或失联后须重新申请。' :
            '松手、切页、失焦或失联后须重新申请控制权。');
        el('duty-control').hidden = duty === undefined;
        if (duty !== undefined && d) {
            field('duty-scale').max = String(d.max_duty_pct);
            field('duty-scale').value = String(duty);
            text('duty-pct',duty + '%');
            text('duty-hint','可调 1–' + d.max_duty_pct + '% · 控制器根据轮速自动调节输出');
        }
        for (const id of ['speed-scale','duty-scale','reset-drive','idle-limit','maximum']) disable(id,locked());
        text('drive-prefs',!d ? '请先连接设备。' : locked() ? '请先释放控制权。' :
            (temporary ? '仅本次有效。' : '偏好保存在本机浏览器。') +
            (observe ? '设备只读，调整不会驱动电机。' : '下次手动驾驶时生效，调整不会启动车轮。'));
        rows('product',{'名称':d?.name,'固件':d?.firmware,'网络模式':d?.network,
            '配置版本':d?.config_version, '平移上限 m/s':d?.linear,'偏航上限 rad/s':d?.yaw});
        const quality = !f || bot.rtt == null ? '无有效样本'
            : bot.rtt < 50 ? '良好' : bot.rtt < 100 ? '延迟偏高' : '延迟高，申请许可可能超时';
        rows('diagnostics',{'往返耗时 ms':f && bot.rtt,'链路':quality,
            ...(bot.localPair && d?.drive_ttl_ms ? {'运动指令有效期 ms':d.drive_ttl_ms} : {}),
            ...(bot.localPair ? {'最近运动回执 ms':bot.driveRtt} : {}),
            '请求拒绝':bot.rejected,
            '可用堆 B':f?.heap || null,'最大连续块 B':f?.largest || null,'任务栈水位 B':f?.stack || null});
        const allow = d?.configurable && bot.secure && authorized;
        el('wifi').hidden = !allow;
        text('config-hint', !d?.configurable ? '该服务不提供无线配置。' : !allow ?
            '请在受信任的设备页面完成配对认证。' : '停机且无租约时可更新。网络重启后请重新连接并核对配置版本。');
        disable('save',!bot.canConfigure);
        el('events').replaceChildren(...bot.events.slice(0,10).map(entry => {
            const li = document.createElement('li'); li.textContent = entry; return li;
        }));
    }
}

window.addEventListener('blur',() => bot.release());
window.addEventListener('pagehide',() => { bot.release(); bot.close(); });
document.addEventListener('visibilitychange',() => { if (document.hidden) bot.release(); });
window.addEventListener('orientationchange',() => bot.release());
setInterval(() => { if (page === 'readings' || page === 'nav' || page === 'debug') render(); },250);
bot.connect();
