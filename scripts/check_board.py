"""在临时目录经 XPlat 公共 CLI 验证静态接线、资源上限与错误恢复。"""
from copy import deepcopy
from itertools import combinations
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
FROZEN = ("components", "boards", "ports", "src", "project.json")
# 独立参考表。AT8236 IN1/IN2，随后为六针插座第 3/4 脚，不推断 A/B 正方向。
TABLE = {
    "m1-in1": 4, "m1-in2": 5, "m1-p3": 6, "m1-p4": 7,
    "m2-in1": 15, "m2-in2": 16, "m2-p3": 17, "m2-p4": 18,
    "m3-in1": 8, "m3-in2": 3, "m3-p3": 20, "m3-p4": 19,
    "m4-in1": 46, "m4-in2": 9, "m4-p3": 10, "m4-p4": 11,
    "imu.sda": 12, "imu.scl": 13, "status-led": 48, "sonar.trig": 21, "sonar.echo": 47,
    "supply.sense": 14,
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def compare(signals):
    if signals != TABLE:
        wrong = [(k, TABLE.get(k), signals.get(k)) for k in sorted(TABLE.keys() | signals.keys())
                 if TABLE.get(k) != signals.get(k)]
        raise ValueError(f"引脚与检查表不符（信号、期望、实际）{wrong}")


def resolve(cli, folder, out, errors=()):
    job = subprocess.run([sys.executable, "-B", cli, "resolve", "--project", folder / "project.json",
                          "--output", out], capture_output=True, text=True)
    if errors:
        require(job.returncode != 0 and not out.exists() and all(k in job.stderr for k in errors),
                f"未得到预期失败 {errors}: {job.returncode} {job.stderr}")
        print("PASS 拒绝", job.stderr.strip(), flush=True)
        return None
    require(job.returncode == 0, job.stderr)
    return json.loads(out.read_text(encoding="utf-8"))


def signals_of(plan):
    board = plan["hardware"]["board"]
    devices = plan["device_bindings"]["instances"]
    claims = plan["resource_assignments"]
    signals = {}
    for key in board["onboard"]:
        if key.startswith("m"):
            pin = board["routes"][key]["pins"]["io"]
            require(claims[pin] == {"owner": "board.fishbot-4wd." + key, "policy": "reserved"}, key)
            signals[key] = plan["hardware"]["soc"]["pins"][pin]
    for pin, rec in claims.items():
        if rec.get("owner") in ("sonar.trig", "sonar.echo", "supply.sense"):
            signals[rec["owner"]] = plan["hardware"]["soc"]["pins"][pin]
    for wire, pin in devices["imu-bus"]["pins"].items():
        signals["imu." + wire] = pin
    signals["status-led"] = devices["status-led"]["pins"]["io"]
    return signals


def verify(plan):
    require((plan["board"], plan["revision"], plan["target"]) ==
            ("fishbot-4wd", "v2-reference", "fishbot-s3-v2"), "板或目标身份不符")
    require(plan["build"]["config"]["sdk_commit"] == "880a203ae603d08a94d06aa01e0d6761958e5e9e", "SDK 修订不符")
    compare(signals_of(plan))
    allocated = plan["resource_assignments"]
    for owner, keys in [("target.fishbot-s3-v2", ("gpio.GPIO43", "gpio.GPIO44", "uart.UART0", "irq.UART0")),
                        ("imu-bus", ("gpio.GPIO12", "gpio.GPIO13", "i2c.I2C0", "irq.I2C0")),
                        ("status-led", ("gpio.GPIO48",))]:
        require(all(allocated[k]["owner"] == owner for k in keys), owner)
    for pool, expected in [("pcnt.UNIT", {"fishbot.board": 4}),
                           ("rmt.RX", {"fishbot.board": 1})]:
        r = allocated[pool]
        require(r["policy"] == "dynamic" and r["capacity"] == 4 and r["requests"] == expected, pool)
    devices = plan["device_bindings"]["instances"]
    require(set(devices) == {"imu-bus", "status-led"}, "存在额外设备")
    require(devices["imu-bus"]["binding"]["values"] == [0, 12, 13, 100000], "I2C0 值不符")
    require(devices["status-led"]["binding"]["values"] == [48, 1], "LED 值不符")
    source = plan["generated"]["generated/xp_devices.c"]
    require("xp_device_imu_bus = {0UL, 12UL, 13UL, 100000UL}" in source
            and "xp_device_status_led = {48UL, 1UL}" in source, "生成的 C 绑定不符")
    require(plan["hardware"]["board"]["routes"]["console"]["pins"] ==
            {"tx": "gpio.GPIO43", "rx": "gpio.GPIO44"}, "UART0 引脚顺序不符")
    print("PASS 22 个功能信号，另计 UART0 43/44，I2C 和 LED 静态绑定，PCNT 4/4，RMT RX 1/4", flush=True)


def run_board(cli):
    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        base = resolve(cli, ROOT, work / "base.json")
        verify(base)
        signals = signals_of(base)
        count = 0
        for a, b in combinations(signals, 2):
            swapped = dict(signals)
            swapped[a], swapped[b] = swapped[b], swapped[a]
            try:
                compare(swapped)
            except ValueError:
                count += 1
        require(count == 231, "未能发现全部换位")
        print("PASS 独立信号表检测到 231 种两两互换（内存测试）", flush=True)
        sample = work / "copy"
        sample.mkdir()
        for path in FROZEN:
            source = ROOT / path
            if source.is_dir():
                shutil.copytree(source, sample / path)
            else:
                shutil.copyfile(source, sample / path)
        pfile, bfile = sample / "project.json", sample / "boards/fishbot_4wd_v2/board.json"
        project = json.loads(pfile.read_text(encoding="utf-8"))
        board = json.loads(bfile.read_text(encoding="utf-8"))

        def test(label, expected=(), *, claim=None, change=None):
            p, b = deepcopy(project), deepcopy(board)
            if claim:
                p["hardware"]["claims"].append(claim)
            if change:
                change(p["hardware"], b)
            pfile.write_text(json.dumps(p), encoding="utf-8")
            bfile.write_text(json.dumps(b), encoding="utf-8")
            return resolve(cli, sample, work / (label + ".json"), expected)

        test("console", ("missing ESP-IDF console route",), change=lambda h, b: b.pop("console"))
        test("wrong", ("differs from target",), change=lambda h, b: b.update(revision="other"))
        for pad, owner, key in [(14, "extra-sense", "supply.sense"),
                                (17, "gateway", "m2-p3"), (18, "imu.text", "m2-p4"),
                                (19, "usb", "m3-p4"), (20, "usb", "m3-p3"), (43, "extra", "target.")]:
            pin = "gpio.GPIO" + str(pad)
            test(f"conflict-{pad}", (pin, owner, key, "conflicts with"), claim={"resource": pin, "owner": owner})
        test("usb-reservation", ("onboard", "overlaps", "usb"),
             change=lambda h, b: b["reserved"].update(usb=["gpio.GPIO19", "gpio.GPIO20"]))
        for pad, key in [(3, "m3-in2"), (46, "m4-in1")]:
            def loose(h, b):
                b["onboard"].remove(key)
                del b["reserved"][key]
            pin = "gpio.GPIO" + str(pad)
            test(f"strap-{pad}", (pin, "strapping", "loose"),
                 claim={"resource": pin, "owner": "loose"}, change=loose)
        test("pcnt5", ("pcnt.UNIT", "capacity 4 exceeded", "probe"),
             claim={"resource": "pcnt.UNIT", "owner": "probe", "requires": {"units": 1}})
        test("rmt5", ("rmt.RX", "capacity 4 exceeded", "probe"),
             claim={"resource": "rmt.RX", "owner": "probe", "requires": {"units": 4}})
        test("mcpwm", ("mcpwm.OPERATOR0", "unknown resource"),
             claim={"resource": "mcpwm.OPERATOR0", "owner": "drive"})
        test("binding", ("missing or unknown device aliases",),
             change=lambda h, b: h["bindings"]["fishbot.app"].pop("status"))

        # 引入仓内实际诊断 Provider，验证它与四个编码器在同一分配表上竞争。
        component = sample / "src/component.json"
        original = component.read_bytes()
        app = json.loads(original)
        app["requires"]["diagnostics.idf-instrument"] = 1
        component.write_text(json.dumps(app), encoding="utf-8")
        diag = deepcopy(project)
        diag["manifests"].append("@xplat/platform/providers/native/esp-idf/peripherals/provider.json")
        pfile.write_text(json.dumps(diag), encoding="utf-8")
        resolve(cli, sample, work / "diagnostic.json", ("pcnt.UNIT", "capacity 4 exceeded", "esp-idf.instrument"))
        # Full board ownership is restored for the positive case below.
        component.write_bytes(original)

        def invert(h, b):
            for section in ("routes", "reserved"):
                part = b[section]
                part["m1-in1"], part["m1-in2"] = part["m1-in2"], part["m1-in1"]

        changed = test("inverted", change=invert)
        try:
            compare(signals_of(changed))
        except ValueError as error:
            print("PASS CLI 允许无冲突换线，独立表拒绝", error, flush=True)
        else:
            raise ValueError("检查表漏检 IN1 与 IN2 互换")
        restored = test("restored")
        verify(restored)
        for field in ("device_bindings", "resource_assignments", "generated"):
            require(base[field] == restored[field], f"恢复时 {field} 改变")
        print("PASS 还原板描述后资源、设备绑定与生成内容一致", flush=True)


if __name__ == "__main__":
    run_board(Path(sys.argv[1]).resolve())
