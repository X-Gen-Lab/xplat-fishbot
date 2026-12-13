export type Vector = [number, number, number];
export type Point = [number, number];
export interface Info {
    name: string;
    firmware: string;
    mode: 'host' | 'mobile' | 'hybrid' | 'ros';
    network: string;
    commissioned: boolean;
    manual?: boolean;
    simulated: boolean;
    motion: boolean;
    auth_required: boolean;
    authenticated: boolean;
    navigation: boolean;
    configurable: boolean;
    mecanum: boolean;
    config_version: number;
    linear: number;
    yaw: number;
    idle_s?: number;
    drive_ttl_ms?: number;
    max_duty_pct?: number;
    pid_default?: Vector;
}

// Fixed-point PID triplets match the controller's integer wire fields.
export function validPID(p: unknown): p is Vector {
    return Array.isArray(p) && p.length === 3 && p.every(Number.isInteger)
        && p[0] >= 50 && p[0] <= 400 && p[1] >= 0 && p[1] <= 1600
        && p[2] >= 0 && p[2] <= 30;
}

export function samePID(p: Vector | undefined, q: unknown) {
    return validPID(p) && validPID(q) && p.every((v, i) => v === q[i]);
}

export function encodePID(values: number[]): Vector | undefined {
    const scales = [100, 100, 1000];
    const fixed = values.map((v, i) => Math.round(v * scales[i]));
    return validPID(fixed) && fixed.every((v, i) => v / scales[i] === values[i]) ? fixed : undefined;
}

export function dutyAvailable(value: unknown): value is number {
    return typeof value === 'number' && Number.isInteger(value) && value >= 1 && value <= 100;
}

export function dutyMatches(requested: number | undefined, actual: number | undefined) {
    return requested === undefined || (dutyAvailable(requested) && actual === requested);
}

export function idleChoice(value: unknown): value is number {
    return value === 30 || value === 120 || value === 300 || value === 600;
}

export function localManual(d: Info | null) {
    return d?.manual === true && d.motion === true && d.commissioned === false
        && d.mode === 'mobile' && d.network === 'SoftAP' && d.auth_required === true
        && d.mecanum === true && d.simulated === false && d.navigation === false
        && d.configurable === false;
}

export function deviceStatus(d: Info | null, f: Feedback | null) {
    const unsigned = !d?.commissioned || f?.commissioned === false;
    const manual = localManual(d) && (!f || f.manual === true && f.commissioned === false);
    return {
        observe: !!d && (!d.motion || unsigned && !manual),
        unsigned,
        stop: !!d && (d.mode !== 'ros' || d.navigation),
        status: !d ? null : d.simulated ? '虚拟对象 · 实物未验证' :
            manual ? '现场手动 · 未标定' : unsigned ? '未签收' : '设备报告已签收'
    };
}

export interface Feedback {
    manual?: boolean;
    state: 'BOOT' | 'IDLE' | 'ARMED' | 'RUN' | 'STOP' | 'FAULT';
    reason: number;
    fresh: boolean;
    commissioned: boolean;
    disabled: boolean;
    stationary: boolean;
    owner: string;
    mine: boolean;
    lease: number;
    ready: boolean;
    arm_epoch: number;
    last_seq: number;
    idle_left_s?: number;
    sample_us: number;
    cycle: number;
    worst_us: number;
    missed: number;
    timing_faults: number;
    off_failures: number;
    off_failed: boolean;
    failed_wheel: number;
    faults: number;
    write_mask: number;
    target: number[] | null;
    wheel: number[] | null;
    duty: number[] | null;
    duty_limit_pct?: number;
    pid?: Vector;
    counts: number[] | null;
    twist: Vector | null;
    pose: Vector | null;
    gyro: Vector | null;
    accel: Vector | null;
    range_m: number | null;
    battery_v: number | null;
    supply_ready?: boolean;
    supply_min_v?: number;
    no_progress?: number;
    high_ms?: number;
    stall?: {ms:number, pwm_pct:number, input_v:number, target_mps:number};
    imu_us: number;
    sonar_us: number;
    heap: number | null;
    largest: number | null;
    stack: number | null;
}

export interface Grid {
    width: number;
    height: number;
    resolution: number;
    origin: Vector;
    data: number[];
}
export interface Navigation {
    status: string;
    pose: Vector | null;
    path: Point[];
    remaining_m: number | null;
    map?: Grid | null;
}

// The pointer is expressed in normalized screen coordinates, right and down positive.
export type Curve = 'fine' | 'balanced' | 'direct';
export function isCurve(value: unknown): value is Curve {
    return value === 'fine' || value === 'balanced' || value === 'direct';
}

export function response(x: number, y: number, full = 1, curve: Curve = 'fine', align = false): Point {
    const r = Math.hypot(x, y);
    if (!Number.isFinite(r) || r <= 0.10) return [0, 0];
    const u = (Math.min(r, full) - .10) / (full - .10);
    const gain = curve === 'fine' ? u ** 1.6 : curve === 'direct' ? u : u * (.64 + .36*u);
    if (align) {
        // Reduce thumb drift near a principal axis, preserving radial magnitude.
        const ax = Math.abs(x), ay = Math.abs(y);
        const q = Math.min(ax,ay) / Math.max(ax,ay);
        if (q < .18) {
            const f = Math.max(0,(q-.06)/.12);
            const blend = f*f*(3-2*f);
            if (ax < ay) x *= blend;
            else y *= blend;
        }
    }
    const length = align ? Math.hypot(x,y) : r;
    return [x / length * gain, y / length * gain];
}

export function velocity(stick: Point, turn: number | null, mecanum: boolean,
                         ratio: number, linear: number, yaw: number, local = false,
                         curve: Curve = 'fine', align = false): Vector {
    // Leave room for a fingertip near the rim without changing the dead zone.
    const full = local ? .90 : 1;
    const shape = local ? curve : 'fine';
    const [x, y] = response(...stick, full, shape, local && mecanum && align);
    const rotation = turn === null ? (mecanum ? 0 : x) : response(turn, 0, full, shape)[0];
    // Truncate towards zero so decimal conversion never grows the radial limit.
    const fixed = (n: number) => Math.trunc(n * 1000000) / 1000000 || 0;
    return [fixed(-y * linear * ratio), mecanum ? fixed(-x * linear * ratio) : 0,
            fixed(-rotation * yaw * ratio)];
}

export function safeNumber(value: unknown): value is number {
    return Number.isSafeInteger(value) && (value as number) > 0;
}

export function validGrid(g: Grid): boolean {
    return safeNumber(g.width) && safeNumber(g.height)
        && g.width * g.height <= 512 * 512 && g.width <= 2048 && g.height <= 2048
        && Number.isFinite(g.resolution) && g.resolution > 0
        && Array.isArray(g.origin) && g.origin.length === 3 && g.origin.every(Number.isFinite)
        && Array.isArray(g.data) && g.data.length === g.width * g.height
        && g.data.every(n => Number.isInteger(n) && n >= -1 && n <= 100);
}

// Map coordinate conversion includes the map origin's yaw and inverted screen Y.
export function toMap(g: Grid, u: number, v: number): Point {
    const x = u * g.width * g.resolution, y = (1 - v) * g.height * g.resolution;
    const [ox, oy, a] = g.origin;
    return [ox + x * Math.cos(a) - y * Math.sin(a), oy + x * Math.sin(a) + y * Math.cos(a)];
}

export function toPixel(g: Grid, x: number, y: number): Point {
    const [ox, oy, a] = g.origin;
    return [((x - ox) * Math.cos(a) + (y - oy) * Math.sin(a)) / g.resolution,
            g.height - ((y - oy) * Math.cos(a) - (x - ox) * Math.sin(a)) / g.resolution];
}

export function stamp(session: number, lease: number, epoch: number,
                      frame: Feedback | null, manual = false): boolean {
    return !!(safeNumber(session) && safeNumber(lease) && safeNumber(epoch)
        && frame?.mine === true && frame.lease === lease && frame.arm_epoch === epoch
        && frame.fresh === true && !frame.faults
        && (manual ? frame.manual === true && frame.commissioned === false : frame.commissioned === true)
        && (frame.state === 'ARMED' || frame.state === 'RUN'));
}
