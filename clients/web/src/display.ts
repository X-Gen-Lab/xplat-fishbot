import type {Feedback, Navigation, Grid, Point} from './model.ts';
import {toPixel, toMap, validGrid} from './model.ts';

export const el = <T extends HTMLElement = HTMLElement>(id:string) => document.getElementById(id) as T;
export const text = (id:string, value:unknown) => {
    const s = String(value ?? '—');
    if (el(id).textContent !== s) el(id).textContent = s;
};
export const disable = (id:string, value:boolean) => {
    const control = el<HTMLButtonElement>(id);
    if (control.disabled !== value) control.disabled = value;
};
export const num = (x?: number | null, digits=3) => x != null && Number.isFinite(x)
    ? (Math.abs(x) < .5 * 10 ** -digits ? 0 : x).toFixed(digits) : '—';
export const list = (xs?: number[] | null, digits=3) => xs?.map(n => num(n, digits)).join(' · ') || '—';
export function rows(id: string, values: Record<string, unknown>) {
    const dl = el(id);
    const entries = Object.entries(values);
    while (dl.childElementCount > entries.length) dl.lastElementChild!.remove();
    entries.forEach(([key,value], i) => {
        let r = dl.children[i];
        if (!r) {
            r = document.createElement('div');
            r.append(document.createElement('dt'), document.createElement('dd'));
            dl.append(r);
        }
        if (r.children[0].textContent !== key) r.children[0].textContent = key;
        const val = String(value ?? '—');
        if (r.children[1].textContent !== val) r.children[1].textContent = val;
    });
}
const labels=['fl','fr','rl','rr'];
const plots = labels.map(id => {
    const box = document.createElement('div');
    box.className = 'plot';
    const canvas = document.createElement('canvas');
    canvas.width = 440; canvas.height = 180;
    const title = document.createElement('b');
    title.textContent = id.toUpperCase();
    const value = document.createElement('span');
    const detail = document.createElement('small');
    box.append(title, value, canvas, detail);
    document.querySelector('.plots')!.append(box);
    return {canvas, value, detail, title};
});
const view = document.querySelector('.schematic')!.cloneNode(true) as HTMLElement;
view.querySelectorAll('[id]').forEach(node => { node.id += '-copy'; });
el('top-view').append(view);
const ink = (name: string) => getComputedStyle(document.documentElement).getPropertyValue('--'+name);
const history: Feedback[] = [];

export function record(f: Feedback | null) {
    if (!f || !f.fresh || !(f.commissioned || f.manual)) history.length = 0;
    else {
        history.push(f);
        if (history.length > 100) history.shift();
    }
}
export function wheels(f: Feedback | null) {
    labels.forEach((id,i) => {
        for (const suffix of ['', '-copy']) {
            text(id+suffix, num(f?.wheel?.[i]));
            el(id+suffix).parentElement!.style.visibility = f?.commissioned || f?.manual ? '' : 'hidden';
            const w = el('chassis'+suffix).children[i+1];
            w.setAttribute('color', f?.wheel?.[i] ? 'var(--accent)' : 'var(--ink)');
        }
    });
}

export const reasons = ['正常','已撤销','连接中断','超时','指令无效','配置错误','时序异常',
    '反馈无效','电机堵转','本地停机','驱动写入失败','驱动关断失败','停车超时','计算错误'];
export function monitor(f: Feedback | null, age: number, rtt: number | null, limit: number) {
    text('age', f ? '最近接收 ' + Math.floor(age) + ' ms 前' : '暂无有效采样');
    const scale = Math.max(limit, ...history.flatMap(h => [...h.wheel || [], ...h.target || []].map(Math.abs)));
    el('mapping').hidden = f?.commissioned !== false;
    plots.forEach(({canvas,value,detail,title}, i) => {
        title.textContent = !f ? '—' : f.commissioned ? labels[i].toUpperCase() : 'M'+(i+1);
        const g = canvas.getContext('2d')!;
        const {width:w,height:h} = canvas;
        g.clearRect(0,0,w,h);
        g.fillStyle = ink('line');
        for (let y=1; y<4; y++) g.fillRect(0,h*y/4,w,2);
        for (let x=1; x<10; x++) g.fillRect(w*x/10,0,1,h);
        if (f && scale > 0) {
            for (const series of ['target','wheel'] as const) {
                g.lineWidth = series === 'wheel' ? 4 : 3;
                g.strokeStyle = ink(series === 'wheel' ? 'accent' : 'muted');
                g.setLineDash(series === 'target' ? [10, 6] : []);
                g.beginPath();
                let last = 0;
                for (const item of history) {
                    const v = item[series]?.[i];
                    if (v == null || !Number.isFinite(v)) { last = 0; continue; }
                    const x = w * (1 - (f.sample_us - item.sample_us) / 10000000);
                    const y = h * (.5 - v * .42 / scale);
                    if (!last || item.sample_us - last > 180000) g.moveTo(x,y);
                    else g.lineTo(x,y);
                    last = item.sample_us;
                }
                g.stroke();
            }
        }
        value.textContent = num(f?.target?.[i]) + ' / ' + num(f?.wheel?.[i]);
        detail.textContent = '计数 ' + (f?.counts?.[i] ?? '—') + ' · 输出 ' + num(f?.duty?.[i]);
    });
    rows('motion', {'速度 m/s':list(f?.twist?.slice(0,2)), '角速率 rad/s':num(f?.twist?.[2]),
        '位置 m':list(f?.pose?.slice(0,2)), '航向 rad':num(f?.pose?.[2]), '曲线范围': '10 s · ±' + num(scale)});
    rows('sensors', {'加速度 m/s²':list(f?.accel,2), '角速率 rad/s':list(f?.gyro,2),
        'IMU 采样 μs':f?.gyro ? f.imu_us : null, '超声波 m':num(f?.range_m),
        '测距采样 μs':f?.range_m == null ? null : f.sonar_us,
        '板端估算电压 V': f?.battery_v == null ? '— 未标定或无数据' : num(f.battery_v,2),
        '电机供电判断':!f?.manual ? '—' : f.supply_ready ? '已就绪' : '请检查电池与开关',
        '高占空比无反馈': f?.high_ms == null ? '—' : f.high_ms+' ms / 2000 ms'});
    rows('timing', {'周期序号':f?.cycle, '最坏耗时 μs':f?.worst_us, '漏唤醒':f?.missed,
        '时序故障':f?.timing_faults, '控制采样 μs':f?.sample_us, '往返耗时 ms':rtt});
    rows('safety', {'控制状态':f?.state, '状态原因':f && reasons[f.reason], '故障位':f?.faults,
        '故障通道': f?.failed_wheel || null, '软件关断':f && (f.disabled ? '已确认' : '未确认'),
        '关断失败次数':f?.off_failures, '本周期写入掩码':f && '0b'+f.write_mask.toString(2).padStart(4,'0')});
}

const status: Record<string,string> = {
    UNAVAILABLE:'不可用', IDLE:'待命', ARMING:'申请许可中', PENDING:'等待接纳', ACTIVE:'导航中',
    CANCELLING:'等待取消', CANCELED:'已取消', SUCCEEDED:'目标已到达', ABORTED:'中止', FAULT:'故障',
};

export class Chart {
    private canvas = el<HTMLCanvasElement>('map');
    private bitmap = document.createElement('canvas');
    private grid: Grid | null = null;
    private report: Navigation | null = null;
    private time = 0;
    private mapTime = 0;
    goal: Point | null = null;
    get fresh() { return this.report && performance.now() - this.time < 900; }
    get available() {
        return !!(this.fresh && this.grid && this.report?.pose && this.report.status !== 'UNAVAILABLE'
            && performance.now() - this.mapTime < 2500);
    }
    receive(n: Navigation | null) {
        this.report = n;
        this.time = performance.now();
        if (!n || n.map === null) this.grid = this.goal = null;
        if (!n?.map) return;
        const grid=n.map;
        if (!validGrid(grid)) throw Error('map');
        if (!this.grid || this.grid.resolution !== grid.resolution || this.grid.width !== grid.width
            || this.grid.height !== grid.height || this.grid.origin.some((x,i) => grid.origin[i] !== x))
            this.goal = null;
        this.grid=grid;
        this.mapTime=this.time;
        this.bitmap.width=grid.width; this.bitmap.height=grid.height;
        const ctx=this.bitmap.getContext('2d')!;
        const bmp=ctx.createImageData(grid.width,grid.height);
        for (let i=0; i<grid.data.length; i++) {
            const offset=4*((grid.height-1-Math.floor(i/grid.width))*grid.width+i%grid.width);
            const v=grid.data[i] < 0 ? 165 : 245-2.2*grid.data[i];
            bmp.data[offset]=v; bmp.data[offset+1]=v+5; bmp.data[offset+2]=v+8;
            bmp.data[offset+3]=255;
        }
        ctx.putImageData(bmp,0,0);
    }
    select(e: MouseEvent) {
        if (!this.available || !this.grid) return;
        const r=this.canvas.getBoundingClientRect();
        const u=(e.clientX-r.left)/r.width, v=(e.clientY-r.top)/r.height;
        this.goal=toMap(this.grid,u,v);
    }
    paint() {
        const n=this.fresh ? this.report : null;
        const grid=this.grid;
        this.canvas.hidden=!this.available;
        text('nav-status',n && status[n.status]);
        text('map-info',this.available ? '轻触地图选点 · 青色为机器人，红色为目标' : '等待有效地图和位姿');
        rows('nav-info',{'机器人 m, rad':list(n?.pose,2), '目标 m':list(this.goal,2),
            '剩余距离 m':num(n?.remaining_m,2), '状态': n && status[n.status]});
        if (!grid || !this.available || !n?.pose) return;
        const c=this.canvas;
        const scale=900/Math.max(grid.width,grid.height);
        c.width=Math.round(grid.width*scale); c.height=Math.round(grid.height*scale);
        const ctx=c.getContext('2d')!;
        ctx.imageSmoothingEnabled=false;
        ctx.drawImage(this.bitmap,0,0,c.width,c.height);
        ctx.scale(c.width/grid.width,c.height/grid.height);
        ctx.beginPath();
        for (const point of n.path) ctx.lineTo(...toPixel(grid,...point));
        ctx.strokeStyle='#00796d'; ctx.lineWidth=5/scale; ctx.stroke();
        if (this.goal) {
            ctx.fillStyle='#c93644'; ctx.beginPath();
            ctx.arc(...toPixel(grid,...this.goal),13/scale,0,2*Math.PI); ctx.fill();
        }
        ctx.translate(...toPixel(grid,n.pose[0],n.pose[1]));
        ctx.rotate(grid.origin[2]-n.pose[2]);
        ctx.scale(1/scale,1/scale);
        ctx.beginPath(); ctx.moveTo(22,0); ctx.lineTo(-15,-14); ctx.lineTo(-9,0);
        ctx.lineTo(-15,14); ctx.closePath(); ctx.fillStyle='#00796d'; ctx.fill();
        ctx.strokeStyle='#fff'; ctx.lineWidth=3; ctx.stroke();
    }
}
