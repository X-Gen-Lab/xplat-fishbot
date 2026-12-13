import {disable, el, text} from './display.ts';
import {encodePID, samePID, validPID} from './model.ts';
import type {Feedback, Vector} from './model.ts';
import type {Robot} from './client.ts';

type Sample = {us:number, target:number[], speed:number[], pwm:number[]};
type Run = {epoch:number, pid:Vector, cap:number, samples:Sample[]};
const fields = ['kp','ki','kd'].map(k => el<HTMLInputElement>('pid-' + k));
const tabs = ['pid-a','pid-b'];
const wheels = Array.from(el('pid-wheels').querySelectorAll('button'));
const tag = (i:number) => i ? 'B' : 'A';
const format = (p:Vector) => [(p[0]/100).toFixed(2),(p[1]/100).toFixed(2),(p[2]/1000).toFixed(3)];
const four = (v:number[] | null): v is number[] => !!v && Array.isArray(v)
    && v.length === 4 && v.every(x => Number.isFinite(x));

// Everything stays in this page. Only an explicit zero-speed ARM carries a
// choice to the board. Recording a sample cannot submit any command.
export class Tuning {
    private key = '';
    private saved: Vector[] = [];
    private defaults?: Vector;
    private active = 0;
    private editing = 0;
    private wheel = 0;
    private allowed = false;
    private dirty = false;
    private note = '';
    private runs: (Run | undefined)[] = [];
    private redraw = true;

    constructor(private bot:Robot, go:(page:string)=>void) {
        el('pid-drive').onclick = () => go('drive');
        el('pid-link').onclick = () => go('debug');
        tabs.forEach((id,i) => el(id).onclick = () => this.select(i));
        fields.forEach(field => field.oninput = () => {
            this.dirty = true;
            this.note = '';
            this.controls();
        });
        el('pid-default').onclick = () => {
            if (!this.allowed || !this.defaults) return;
            this.fill(this.defaults);
            this.dirty = true;
            this.note = '';
            this.controls();
        };
        el('pid-form').onsubmit = e => {
            e.preventDefault();
            const pid = this.values();
            if (!this.idle() || !pid || !this.defaults) return;
            this.saved[this.editing] = pid;
            this.active = this.editing;
            this.select(this.active);
            this.note = '已选择 ' + tag(this.active) + ' 组，申请运动许可时生效。';
            this.controls();
        };
        wheels.forEach((button,i) => button.onclick = () => {
            this.wheel = i;
            this.paint();
        });
        el('pid-export').onclick = () => this.csv();
        window.addEventListener('resize', () => { this.redraw = true; });
    }

    get group() { return tag(this.active); }
    get choice() { return this.defaults ? this.saved[this.active] : undefined; }

    private idle() {
        const b = this.bot, f = b.frame;
        return !!(b.localPair && b.authorized && f?.manual && !f.commissioned
            && !b.lease && !b.waiting('CLAIM_CONTROL') && !b.waiting('ARM') && f.state === 'IDLE'
            && !f.faults && f.disabled && f.stationary && f.owner === 'NONE');
    }

    private values() { return encodePID(fields.map(f => f.valueAsNumber)); }
    private fill(p:Vector) { format(p).forEach((v,i) => fields[i].value = v); }
    private select(i:number) {
        this.editing = i;
        this.note = '';
        this.dirty = false;
        if (this.saved[i]) this.fill(this.saved[i]);
        tabs.forEach((id,j) => el(id).setAttribute('aria-pressed',String(i === j)));
        this.controls();
    }

    private controls() {
        const p = this.choice;
        const ok = !!this.values();
        const group = tag(this.editing);
        text('pid-current',p ? '下次驾驶 · ' + tag(this.active) + ' 组　' + format(p).join(' / ') : '等待设备');
        text('pid-save','使用 ' + group + ' 组');
        text('pid-status', !p ? '当前连接不支持调参。' :
            !this.bot.authorized ? '请先到设备页完成配对。' :
            !this.allowed ? '等待停车、释放控制权和有效反馈。' :
            !ok ? '请核对范围，Kp 和 Ki 最多两位小数，Kd 最多三位。' :
            this.dirty ? '修改尚未应用，切换参数组会放弃草稿。' :
            this.note || '仅本页有效。选择参数不会启动车轮。');
        el('pid-status').classList.toggle('invalid',this.allowed && !ok);
        fields.forEach(f => { if (f.disabled === this.allowed) f.disabled = !this.allowed; });
        disable('pid-save',!this.allowed || !ok);
        disable('pid-default',!this.allowed);
    }

    render(page:string) {
        const info = this.bot.info;
        const p = this.bot.localPair ? info?.pid_default : undefined;
        const key = p && info ? JSON.stringify([info.name,info.firmware,p]) : '';
        if (key !== this.key) {
            this.key = key;
            this.defaults = p;
            this.saved = p ? [p,p] : [];
            this.active = 0;
            this.runs = [];
            this.redraw = true;
            this.select(0);
        }
        el('pid-tab').hidden = !p && page !== 'debug';
        el('pid-link').hidden = !p;
        el('nav-tab').hidden = (!!p || page === 'debug') && page !== 'nav';
        if (page !== 'debug') { this.redraw = true; return; }
        this.allowed = !!p && this.idle();
        this.controls();
        if (this.redraw) this.paint();
    }

    capture(f:Feedback | null) {
        if (!f || !this.bot.enabled || !f.fresh || f.state !== 'RUN' || !f.mine
            || !validPID(f.pid) || !samePID(this.choice, f.pid) || !f.duty_limit_pct
            || !four(f.wheel) || !four(f.target) || !four(f.duty) || !Number.isSafeInteger(f.sample_us)) return;
        // Do not evict the measured run during a long neutral hold.
        if (f.disabled && !f.target.some(Boolean) && !f.wheel.some(Boolean)) return;
        let run = this.runs[this.active];
        if (!run || run.epoch !== f.arm_epoch) {
            if (!f.target.some(v => v !== 0)) return;
            run = {epoch:f.arm_epoch, pid:f.pid, cap:f.duty_limit_pct, samples:[]};
            this.runs[this.active] = run;
        }
        const a = run.samples;
        if (a.length && a[a.length-1].us >= f.sample_us) return;
        a.push({us:f.sample_us,target:f.target,speed:f.wheel,pwm:f.duty});
        if (a.length > 120) a.shift();
        this.redraw = true;
    }

    private paint() {
        this.redraw = false;
        const k = this.wheel;
        wheels.forEach((b,i) => b.setAttribute('aria-pressed',String(i === k)));
        const runs = this.runs;
        const any = runs.some(Boolean);
        el('pid-empty').hidden = any;
        disable('pid-export',!any);
        const box = el('pid-runs');
        box.replaceChildren();
        let high = 0, low = 0, duration = .1;
        runs.forEach((r,i) => {
            if (!r) return;
            let sum = 0, peak = 0;
            const a = r.samples;
            for (const s of a) {
                high = Math.max(high,s.target[k],s.speed[k]);
                low = Math.min(low,s.target[k],s.speed[k]);
                sum += Math.abs(s.speed[k]-s.target[k]);
                peak = Math.max(peak,Math.abs(s.pwm[k]));
            }
            duration = Math.max(duration,(a[a.length-1].us - a[0].us)/1e6);
            const row = document.createElement('div');
            row.textContent = tag(i) + ' · 平均绝对误差 ' + (1000*sum/a.length).toFixed(1)
                + ' mm/s · 峰值 PWM ' + (100*peak).toFixed(1) + '%';
            const detail = document.createElement('small');
            detail.textContent = format(r.pid).join(' / ') + ' · 上限 ' + r.cap + '% · ' + a.length + ' 帧';
            row.append(detail);
            box.append(row);
        });
        const canvas = el<HTMLCanvasElement>('pid-canvas');
        const w = canvas.clientWidth, h = canvas.clientHeight;
        const scale = Math.min(3,window.devicePixelRatio || 1);
        canvas.width = Math.round(w*scale);
        canvas.height = Math.round(h*scale);
        const g = canvas.getContext('2d');
        if (!g || !any || !w) return;
        g.scale(scale,scale);
        const style = getComputedStyle(el('debug'));
        const color = (key:string) => style.getPropertyValue('--'+key).trim();
        const top = Math.ceil(high*1000/20)*20;
        const bottom = Math.floor(low*1000/20)*20;
        const span = top - bottom || 20;
        const x = (t:number) => 42+(w-56)*t/duration;
        const y = (v:number) => 14+(h-40)*(top-v)/span;
        g.fillStyle = color('muted');
        g.font = '11px monospace';
        g.textAlign = 'right';
        for (const value of new Set([top,top-span/2,top-span,0])) {
            if (value && Math.abs(value) < span*.09) continue;
            g.fillText(String(value),36,y(value)+4);
            g.strokeStyle = value ? color('grid') : color('muted');
            g.lineWidth = value ? .6 : 1;
            g.beginPath(); g.moveTo(x(0),y(value)); g.lineTo(x(duration),y(value)); g.stroke();
        }
        g.fillText(duration.toFixed(2)+' s',x(duration),h-7);
        g.textAlign = 'left';
        g.fillText('0 s',x(0),h-7);
        for (const key of ['target','speed'] as const) runs.forEach((r,i) => {
            if (!r) return;
            const a = r.samples;
            g.strokeStyle = g.fillStyle = color(i ? 'trace-b' : 'accent');
            g.lineWidth = key === 'target' ? 1.4 : 2.2;
            g.setLineDash(key === 'target' ? [5,4] : []);
            g.beginPath();
            a.forEach((s,j) => {
                const px = x((s.us-a[0].us)/1e6), py = y(s[key][k]*1000);
                if (!j || s.us-a[j-1].us > 250000) g.moveTo(px,py);
                else g.lineTo(px,py);
                if (a.length === 1) g.fillRect(px-2,py-2,4,4);
            });
            g.stroke();
        });
    }

    private csv() {
        const data = ['group,kp,ki,kd,cap_pct,elapsed_us,motor,target_mps,speed_mps,signed_bridge_duty'];
        this.runs.forEach((r,i) => r?.samples.forEach(s => {
            for (let k=0;k<4;k++) data.push([tag(i),...format(r.pid),r.cap,s.us-r.samples[0].us,
                k+1,s.target[k],s.speed[k],s.pwm[k]].join(','));
        }));
        if (data.length === 1) return;
        const a = document.createElement('a');
        a.href = URL.createObjectURL(new Blob([data.join('\r\n')+'\r\n'],{type:'text/csv;charset=utf-8'}));
        a.download = 'fishbot-pid.csv';
        a.click();
        setTimeout(() => URL.revokeObjectURL(a.href),30000);
    }
}
