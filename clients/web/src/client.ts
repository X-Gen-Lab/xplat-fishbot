import {deviceStatus, dutyAvailable, dutyMatches, idleChoice, localManual, safeNumber, samePID, stamp, validPID} from './model.ts';
import type {Feedback, Info, Navigation, Vector} from './model.ts';

const errors: Record<string, string> = {
    POWER: '电机供电未就绪，请检查电池和独立电源开关',
    AUTH: '设备未认证或密钥有误', BUSY: '控制权已占用或底盘尚未静止',
    EXPIRED: '指令已过期', NOT_READY: '底盘尚未允许申请', NOT_ARMED: '许可未确认',
    SEQUENCE: '请求顺序无效', LEASE: '控制租约失效', LIMIT: '速度或占空比超出设备范围',
    NAV_REJECTED: '导航网关未接纳目标', CONFIG_FAILED: '配置未提交',
    SESSION: '会话已失效', OBSERVE_ONLY: '设备仅允许观测', UNAVAILABLE: '能力不可用',
    STALE: '设备反馈过期', STOP_FAILED: '未确认撤销，请检查关断结果', CONFLICT: '配置版本已变化',
};

type Op = 'HELLO' | 'DEVICE_INFO' | 'AUTH' | 'TIME_SYNC' | 'CLAIM_CONTROL' |
    'ARM' | 'DRIVE' | 'STOP' | 'RELEASE' | 'CONFIG' | 'NAV_GOAL' | 'NAV_CANCEL';
type Reply = {
    v: number; type: string; session: number; id: number; op: string; code: string;
    ticket?: number; lease?: number;
};
const now = () => performance.now();
const MANUAL_DRIVE_MS = 500;
const MAX_BUFFERED_BYTES = 512;

export class Robot {
    info: Info | null = null;
    feedback: Feedback | null = null;
    age = 0;
    rtt: number | null = null;
    message = '';
    lease = 0;
    linking = false;
    navigating = false;
    rejected = 0;
    events: string[] = [];
    private socket: WebSocket | null = null;
    private session = 0;
    private request = 0;
    private pending = new Map<number, {op: Op; sent: number}>();
    private ticket = 0;
    private ticketAt = 0;
    private lastSync = 0;
    private lastFrame = 0;
    private started = 0;
    private sequence = 0;
    private epoch = 0;
    private armedAt = 0;
    private restingSeq = 0;
    private armAccepted = false;
    private requestedDuty?: number;
    private requestedPID?: Vector;
    private leaving = false;
    private lastDrive = 0;
    private sentMotion = false;
    private lastSent: Vector = [0,0,0];
    driveRtt: number | null = null;
    private lastAck: number | null = null;
    get linkRtt() {
        return this.driveWindow && this.lastAck !== null && now() - this.lastAck < MANUAL_DRIVE_MS
            ? this.driveRtt ?? this.rtt : this.rtt;
    }
    get centering() { return !!this.restingSeq; }
    private held = false;
    intent: Vector = [0, 0, 0];

    private readonly update: () => void;
    private readonly resetInputs: () => void;
    private readonly onFeedback: (f: Feedback | null) => void;
    private readonly onNav: (n: Navigation | null) => void;

    constructor(update: () => void, resetInputs: () => void,
                onFeedback: (f: Feedback | null) => void,
                onNav: (n: Navigation | null) => void) {
        this.update = update;
        this.resetInputs = resetInputs;
        this.onFeedback = onFeedback;
        this.onNav = onNav;
        setInterval(() => this.tick(), 10);
        // Mobile engines may defer ordinary timers during gesture recognition.
        // Timers and animation frames share one gate and consume only the latest intent.
        const frame = () => {
            if (this.lease && !document.hidden) this.tick();
            requestAnimationFrame(frame);
        };
        requestAnimationFrame(frame);
    }

    // The longer window applies only after a local manual ARM is confirmed.
    private get driveWindow() {
        return this.epoch && this.info?.drive_ttl_ms === MANUAL_DRIVE_MS && this.localPair
            ? MANUAL_DRIVE_MS : 0;
    }
    private get sendGap() { return this.driveWindow || 105; }
    private get telemetryGap() { return this.driveWindow || 180; }
    get live() {
        return this.feedback?.fresh === true && now() - this.lastFrame < this.telemetryGap;
    }
    get frame() { return this.live ? this.feedback : null; }
    get authorized() { return this.info?.authenticated === true; }
    get localPair() {
        return localManual(this.info) && location.protocol === 'http:'
            && location.host === '192.168.4.1';
    }
    get keepControl() { return this.localPair && idleChoice(this.info?.idle_s); }
    get canShift() {
        return this.keepControl && this.enabled && !this.held && !this.restingSeq
            && this.frame?.disabled === true;
    }
    get canControl() {
        const f = this.frame;
        return this.authorized && this.info?.motion === true && f?.faults === 0
            && (this.localPair ? f.manual === true && f.commissioned === false && f.supply_ready === true
                : this.info.commissioned === true && f.commissioned === true);
    }
    get mine() { return !!this.lease && this.frame?.mine && this.frame.lease === this.lease; }
    get enabled() {
        return this.canControl && !this.leaving
            && (!this.requestedPID || samePID(this.requestedPID, this.frame?.pid))
            && dutyMatches(this.requestedDuty, this.frame?.duty_limit_pct)
            && stamp(this.session, this.lease, this.epoch, this.frame, this.localPair);
    }
    get canClaim() {
        const f = this.frame;
        return !this.lease && !this.leaving && this.canControl && !this.waiting('CLAIM_CONTROL')
            && f?.owner === 'NONE' && f.state === 'IDLE' && f.disabled && f.stationary === true;
    }
    get canArm() {
        return !!(this.mine && this.canControl && !this.leaving && this.frame?.ready
            && this.frame.state === 'IDLE' && !this.navigating && !this.armAccepted
            && !this.waiting('ARM') && !this.waiting('NAV_GOAL'));
    }
    get connected() { return !!this.socket; }
    get secure() {
        return location.protocol === 'https:' || (this.info?.mode === 'host'
            && ['localhost', '127.0.0.1', '[::1]'].includes(location.hostname));
    }
    get canConfigure() {
        return this.secure && this.authorized && !!this.info?.configurable
            && this.frame?.owner === 'NONE' && this.frame.disabled && this.frame.stationary === true
            && this.frame.state === 'IDLE'
            && !this.waiting('CONFIG') && !this.lease;
    }
    waiting(op: Op) { return Array.from(this.pending.values()).some(x => x.op === op); }

    private log(event: string) {
        this.events.unshift(new Date().toISOString() + '  ' + event);
        if (this.events.length > 100) this.events.pop();
    }
    warn(text: string) {
        this.message = text;
        this.log(text);
        this.update();
    }

    connect() {
        if (this.socket) return;
        this.message = '';
        this.request = this.sequence = this.ticket = this.session = 0;
        this.lastSync = this.lastFrame = this.started = now();
        this.linking = true;
        const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://')
            + location.host + '/ws');
        this.socket = ws;
        ws.onopen = () => { if (this.socket === ws) this.send('HELLO'); };
        ws.onmessage = event => {
            if (this.socket !== ws) return;
            try {
                if (typeof event.data !== 'string' || event.data.length > 1100000) throw Error();
                this.receive(JSON.parse(event.data));
            } catch { this.close('无法读取设备反馈，已断开'); }
        };
        ws.onclose = ws.onerror = () => {
            if (this.socket === ws) this.close('连接已断开，请在设备页重新连接');
        };
        this.update();
    }

    close(reason = '') {
        const ws = this.socket;
        this.socket = null;
        ws?.close();
        this.log(reason || '已断开');
        if (!this.message.startsWith('已提交配置版本')) this.message = reason;
        this.pending.clear();
        this.linking = false;
        this.driveRtt = this.rtt = this.info = this.feedback = null;
        this.onFeedback(null);
        this.onNav(null);
        this.clearLease();
        this.update();
    }

    private send(op: Op, data = {}) {
        const ws = this.socket;
        if (!ws || ws.readyState !== WebSocket.OPEN || this.pending.size >= 8
            || ws.bufferedAmount > MAX_BUFFERED_BYTES || this.request >= 0xffffffff) {
            this.close('链路堵塞或会话失效，请重新连接');
            return;
        }
        const id = ++this.request;
        const message = {v: 1, type: op, id, session: this.session || undefined, ...data};
        this.pending.set(id, {op, sent: now()});
        if (op !== 'DRIVE' && op !== 'TIME_SYNC') this.log('→ ' + op);
        try { ws.send(JSON.stringify(message)); }
        catch { this.close('请求未发出，已断开'); }
    }

    private receive(m: Reply & Feedback & Navigation & Info) {
        if (m.v !== 1) throw Error();
        if (m.type === 'NAVIGATION') {
            // Read-only ROS broadcast. It never issues a lease or a ticket.
            if (this.info?.navigation) this.onNav(m);
            return;
        }
        if (!safeNumber(m.session) || (this.session && m.session !== this.session)) throw Error();
        if (safeNumber(m.ticket)) {
            this.ticket = m.ticket;
            this.ticketAt = now();
        }
        if (m.type === 'TELEMETRY' || m.type === 'FAULT') {
            if (!this.info || !Number.isFinite(m.sample_us) || typeof m.fresh !== 'boolean')
                throw Error();
            if (this.feedback?.state !== m.state) this.log('← ' + m.state);
            // A delayed batch cannot hide a lapse in supervision.
            if (this.lease && !this.leaving && !this.live) this.release();
            this.feedback = m;
            this.lastFrame = now();
            this.age = 0;
            this.onFeedback(m);
            if (m.fresh && (this.info.commissioned !== m.commissioned ||
                !!this.info.manual !== !!m.manual) && !this.waiting('DEVICE_INFO'))
                this.send('DEVICE_INFO');
            if (this.lease && !this.mine) this.clearLease();
            if (this.mine && !this.leaving) {
                const active = m.state === 'ARMED' || m.state === 'RUN';
                if (active && this.requestedPID && !samePID(this.requestedPID, m.pid)) {
                    this.release();
                    this.warn('底盘未确认 PID 参数，已请求撤销');
                } else if (active && !dutyMatches(this.requestedDuty, m.duty_limit_pct)) {
                    this.release();
                    this.warn('底盘未确认占空比上限，已请求撤销');
                } else if (!this.canControl || (this.epoch && !this.enabled)) this.release();
                else if (this.restingSeq && safeNumber(m.last_seq) && m.last_seq >= this.restingSeq) {
                    if (m.disabled === true && m.write_mask === 0) this.restingSeq = 0;
                    else this.release();
                } else if (this.armAccepted && !this.epoch && m.state === 'ARMED'
                    && safeNumber(m.arm_epoch)) {
                    this.epoch = m.arm_epoch;
                    this.sequence = 0;
                    this.armedAt = now();
                    this.drive();
                }
            }
            this.update();
            return;
        }
        const request = this.pending.get(m.id);
        if (!request) throw Error();
        this.pending.delete(m.id);
        if (m.type === 'ERROR') {
            this.rejected++;
            if (this.leaving && ['RELEASE','NAV_CANCEL','STOP'].includes(request.op))
                this.clearLease();
            if (this.lease && !this.leaving) this.release();
            this.warn((errors[m.code] || '请求被拒绝') + ' · ' + m.code);
            return;
        }
        if (m.type === 'DEVICE_INFO' && ['HELLO', 'DEVICE_INFO'].includes(request.op)) {
            if (!Number.isFinite(m.linear) || !Number.isFinite(m.yaw)
                || (m.drive_ttl_ms !== undefined &&
                    (m.drive_ttl_ms !== MANUAL_DRIVE_MS || !localManual(m)))
                || (m.idle_s !== undefined && (!idleChoice(m.idle_s) || !localManual(m)))
                || (m.pid_default !== undefined && (!validPID(m.pid_default) || !localManual(m)))
                || (m.max_duty_pct !== undefined && !dutyAvailable(m.max_duty_pct))) throw Error();
            this.session = m.session;
            this.info = m;
            this.linking = false;
            this.log('← ' + m.name + ' · ' + m.firmware);
        } else {
            if (m.op !== request.op || !['ACK', 'TIME_SYNC'].includes(m.type)) throw Error();
            switch (request.op) {
            case 'TIME_SYNC':
                this.rtt = Math.round(now() - request.sent);
                return;
            case 'AUTH': this.message = ''; this.send('DEVICE_INFO'); break;
            case 'CONFIG':
                this.warn('已提交配置版本 ' + m.config_version + '，待重启后重新连接核对');
                break;
            case 'CLAIM_CONTROL':
                if (!safeNumber(m.lease)) throw Error();
                this.lease = m.lease;
                break;
            case 'ARM': this.armAccepted = !this.leaving; break;
            case 'NAV_GOAL': this.navigating = !this.leaving; break;
            case 'DRIVE':
                this.lastAck = now();
                this.driveRtt = Math.round(this.lastAck - request.sent);
                this.tick();
                return;
            case 'NAV_CANCEL':
            case 'RELEASE':
            case 'STOP': this.clearLease(); break;
            }
        }
        this.update();
    }

    claim(idle = this.info?.idle_s) {
        if (!this.canClaim) return;
        this.message = '';
        if (this.keepControl && !idleChoice(idle)) return;
        this.send('CLAIM_CONTROL', this.keepControl ? {idle_s:idle} : {});
        this.update();
    }
    arm(duty?: number, pid?: Vector) {
        if (!this.canArm || !this.usableTicket()) return;
        const limit = this.info?.max_duty_pct;
        if (limit === undefined ? duty !== undefined : !dutyAvailable(duty) || duty > limit) {
            this.warn('请在设置中核对本机占空比上限');
            return;
        }
        if (this.info?.pid_default ? !this.localPair || !validPID(pid) : pid !== undefined) {
            this.warn('请在调试页核对速度环参数');
            return;
        }
        this.requestedDuty = duty;
        this.requestedPID = pid;
        this.send('ARM', {lease:this.lease, ticket:this.ticket, duty_pct:duty,
            kp100:pid?.[0], ki100:pid?.[1], kd1000:pid?.[2]});
        this.update();
    }
    goal(x: number, y: number, yaw: number) {
        if (!this.canArm || !this.info?.navigation || !this.usableTicket()) return;
        this.send('NAV_GOAL', {lease:this.lease, ticket:this.ticket, x, y, yaw});
        this.update();
    }
    auth(key: string) {
        if ((this.localPair ? /^[0-9]{8}$/.test(key) : this.secure)
            && !this.waiting('AUTH')) this.send('AUTH', {key});
    }
    configure(mode: string, ssid: string, password: string) {
        if (!this.canConfigure || !this.info) return;
        this.send('CONFIG', {mode, ssid, password, config_version:this.info.config_version});
        this.update();
    }
    private clearInputs() {
        this.held = false;
        this.sentMotion = false;
        this.intent = [0, 0, 0];
        this.resetInputs();
    }
    private clearLease() {
        this.clearInputs();
        this.restingSeq = this.epoch = this.lease = 0;
        // Keep the last measurement for diagnostics, never as a new lease's live RTT.
        this.lastAck = null;
        this.requestedDuty = undefined;
        this.requestedPID = undefined;
        this.armAccepted = this.navigating = this.leaving = false;
    }
    release(stop = false) {
        this.clearInputs();
        this.restingSeq = this.epoch = 0;
        if (this.waiting('CLAIM_CONTROL') && !stop) {
            this.close('已中止控制申请');
            return;
        }
        if (stop && this.authorized && deviceStatus(this.info,this.frame).stop && !this.waiting('STOP')) {
            this.leaving = true;
            this.send('STOP');
        } else if (!this.leaving && this.lease) {
            this.leaving = true;
            this.send(this.navigating || this.waiting('NAV_GOAL') ? 'NAV_CANCEL' : 'RELEASE',
                      {lease:this.lease});
        }
        this.update();
    }
    rest() {
        if (!this.keepControl || !this.enabled || now() - this.lastDrive >= this.sendGap)
            return this.release();
        this.clearInputs();
        // Resuming requires a board sample that applied this zero or a newer one.
        if (!this.restingSeq) {
            this.restingSeq = this.sequence + 1;
            this.drive(true);
        }
        this.update();
    }
    move(v: Vector) {
        if (!this.enabled) return;
        const first = !this.intent.some(Boolean) && v.some(Boolean);
        this.held = true;
        this.intent = v;
        // Returning to the dead zone with the finger down is also a stop.
        if (this.driveWindow && this.sentMotion && !this.restingSeq && !v.some(Boolean)) {
            if (now() - this.lastDrive >= this.sendGap) return this.release();
            this.restingSeq = this.sequence + 1;
            this.drive(true);
            this.update();
            return;
        }
        this.tick();
        if (first && this.driveWindow) this.update();
    }

    private usableTicket() {
        if (this.ticket && now() - this.ticketAt < (this.driveWindow || 125)) return true;
        this.release();
        this.warn('时间凭据已过期，请重新申请控制权');
        return false;
    }
    private drive(neutral = false) {
        if (!this.enabled || !this.usableTicket()) return;
        // Let the previous ACK arrive, without queuing another speed behind it.
        // tick() independently withdraws when the send interval expires.
        // A release zero may overtake the ACK, never the preceding wire frame.
        if (!neutral && this.waiting('DRIVE')) return;
        if (this.sequence >= 0xffffffff) {
            this.release();
            this.warn('驾驶序号已用完，请重新申请控制权');
            return;
        }
        const [vx,vy,wz] = neutral || this.restingSeq ? [0,0,0] : this.intent;
        const buffered = this.socket?.bufferedAmount ?? 0;
        if (buffered > MAX_BUFFERED_BYTES)
            return this.close('发送积压过多，已断开，请重新连接');
        if (buffered) {
            if (!this.driveWindow) {
                this.release();
                this.warn('发送队列未清空，已请求撤销');
                return;
            }
            // Retry from tick() using the latest intent and ticket. Only the
            // initial ARM zero and a single priority stop can follow queued bytes.
            const initialZero = this.sequence === 0 && !vx && !vy && !wz;
            if (!neutral && !initialZero) return;
        }
        this.lastSent = [vx,vy,wz];
        this.sentMotion = !!(vx || vy || wz);
        this.send('DRIVE', {lease:this.lease, ticket:this.ticket, arm_epoch:this.epoch,
                            seq:++this.sequence, vx, vy, wz});
        this.lastDrive = now();
    }
    private tick() {
        if (!this.socket) return;
        const t = now();
        if ((this.linking && t - this.started >= 5000)
            || (!this.linking && t - this.lastFrame >= 2000)
            || Array.from(this.pending.values()).some(r => t - r.sent >= 2000)) {
            this.close('等待设备超时，已断开');
            return;
        }
        if (!this.info) return;
        const age = t - this.lastFrame;
        const maxAge = this.telemetryGap;
        if (age >= maxAge && this.age < maxAge) {
            this.release();
            this.update();
        }
        this.age = age;
        if (document.hidden) return;
        if (this.enabled) {
            const gap = t - this.lastDrive;
            const changing = this.driveWindow && !this.restingSeq && this.held && this.sentMotion
                && this.intent.some((v,i) => this.lastSent[i] !== v);
            if ((!this.keepControl && !this.held && t - this.armedAt >= 5000) || gap >= this.sendGap) {
                const blocked = this.driveWindow && this.socket.bufferedAmount;
                this.release();
                if (blocked && this.connected) this.warn('500 ms 内未能更新速度，已请求释放控制权');
            } else if (gap >= (changing ? 20 : 48) ||
                (this.localPair && !this.restingSeq && !this.sentMotion && this.held &&
                 this.intent.some(v => v !== 0) && !this.socket.bufferedAmount)) {
                // Send the first nonzero vector as soon as the previous ACK allows.
                this.drive();
            }
        }
        // Do not add a diagnostic sync behind a manual speed or a busy socket.
        if (!this.socket || (this.driveWindow && (this.socket.bufferedAmount || this.waiting('DRIVE'))))
            return;
        const interval = !this.lease || this.epoch ? 1000 : this.navigating ? 75 : 30;
        const refreshROS = this.enabled && this.info.mode === 'ros' && this.lastSync < this.lastDrive
            && t - this.lastDrive >= 20 && t - this.lastDrive < 44;
        if (!this.leaving && (refreshROS || t - this.lastSync >= interval) && !this.waiting('TIME_SYNC')) {
            this.lastSync = t;
            this.send('TIME_SYNC', this.ticket ? { ticket:this.ticket } : {});
        }
    }
}
