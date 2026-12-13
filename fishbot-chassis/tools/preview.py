"""Run the firmware renderer on synthetic snapshots. No browser-side drawing."""
import argparse
import base64
from hashlib import sha256
from pathlib import Path
import os
import struct
import subprocess
import tempfile
import zlib

ROOT = Path(__file__).resolve().parents[1]
CAPTIONS = {
    "boot": "启动 · 任务就绪", "uncal": "本地 · 未标定", "locked": "未获许可",
    "running": "已获许可 · 行驶", "ports": "插座视图 · M2 零速", "m2": "M2 反馈无效",
    "wheels": "已标定轮位", "sonar": "超声有效", "echo": "无回波",
    "stale": "IMU 过期", "bus": "设备缺失与总线错误", "init": "感知初始化",
    "odom": "里程计", "invalid": "里程计无效",
    "battery": "电池电压估算", "battery_stale": "电池数据过期",
    "stop": "撤销许可", "stale_control": "控制快照过期",
    "wdt": "看门狗异常", "fault": "控制时序故障", "off": "M2 关断失败",
    "startup": "驱动初始化失败", "system": "系统诊断",
    "extreme": "带符号边界", "peak": "计数上限",
    "armed": "已许可 · 输出禁能", "degraded": "感知异常", "estimate": "未标定估算",
    "timer": "控制定时器启动失败", "channel": "M2 采样故障锁存",
    "write_off": "写失败 · 关断失败", "retried": "重试成功 · 保留关断失败",
    "secondary": "写失败 · 关断失败与超期", "late_off": "超期 · 关断历史",
    "estop_late": "急停 · 关断超期",
}


def rows(frame):
    if len(frame) != 1024:
        raise ValueError("incomplete OLED frame")
    return [bytes(1 & (frame[y // 8 * 128 + x] >> (y % 8))
                  for x in range(128)) for y in range(64)]


def png(lines, scale=1):
    def chunk(key, data):
        return (struct.pack(">I", len(data)) + key + data
                + struct.pack(">I", zlib.crc32(key + data)))

    hdr = struct.pack(">IIBBBBB", len(lines[0]) * scale, len(lines) * scale,
                      8, 3, 0, 0, 0)
    pixels = b"".join((b"\0" + b"".join(bytes([p]) * scale for p in line))
                      * scale for line in lines)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", hdr)
            + chunk(b"PLTE", bytes.fromhex("050c10 b8efff 1b2b33"))
            + chunk(b"IDAT", zlib.compress(pixels, 9)) + chunk(b"IEND", b""))


def render(out, exe=None):
    out.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory() as tmp:
        if exe is None:
            exe = Path(tmp) / ("preview.exe" if os.name == "nt" else "preview")
            subprocess.run([
                os.environ.get("CC", "gcc"), "-std=c99", "-Wall", "-Wextra",
                "-Werror", "-pedantic", "-O2", "-UNDEBUG",
                "-Icomponents/panel/include", "-Icomponents/common/include",
                "tests/host/panel/preview.c", "components/panel/panel.c",
                "components/panel/render.c", "-lm", "-o", exe,
            ], cwd=ROOT, check=True)
        subprocess.run([exe.resolve()], cwd=tmp, check=True)
        frames = {p.stem: p.read_bytes() for p in Path(tmp).glob("*.raw")}
    if frames.keys() != CAPTIONS.keys():
        raise ValueError("captions and fixtures differ")
    tiles = []
    controls = []
    hashes = []
    for name, caption in CAPTIONS.items():
        raw = frames[name]
        lines = rows(raw)
        packed = bytes(int("".join(map(str, line[x:x+8])), 2)
                       for line in lines for x in range(0, 128, 8))
        (out / (name + ".pbm")).write_bytes(b"P4\n128 64\n" + packed)
        data = png(lines)
        (out / (name + ".png")).write_bytes(data)
        hashes.append(f"{sha256(raw).hexdigest()}  {name}")
        src = "data:image/png;base64," + base64.b64encode(data).decode()
        controls.append(f'<button><img alt="{caption}" src="{src}">'
                        f'<span>{caption}</span></button>')
        tiles.append([bytes([2]) * 132] * 2 +
                     [b"\2\2" + line + b"\2\2" for line in lines] +
                     [bytes([2]) * 132] * 2)
    sheet = [b"".join(line) for i in range(0, len(tiles), 5)
             for line in zip(*tiles[i:i+5])]
    (out / "sheet.png").write_bytes(png(sheet, 2))
    (out / "index.html").write_text(HTML.replace("<!--tiles-->", "".join(controls)),
                                    encoding="utf-8")
    digest = "\n".join(hashes) + "\n"
    (out / "frames.sha256").write_text(digest, encoding="ascii")
    if digest != (ROOT / "tests/host/panel/frames.sha256").read_text(encoding="ascii"):
        raise ValueError("OLED pixels changed, inspect the preview before updating hashes")
    print(f"PASS {len(hashes)} OLED pixel hashes, {out / 'index.html'}")


HTML = """<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FishBot 4WD V2 · OLED 像素预览</title>
<style>
*{box-sizing:border-box}body{margin:auto;max-width:1150px;padding:3vw;background:#10191f;
color:#ecf6fa;font:16px/1.6 system-ui,sans-serif}h1{font-size:1.5rem;margin:5px 0}
p,small{color:#abc2ce}small{letter-spacing:.12em}section{display:grid;gap:28px;
grid-template-columns:1.3fr 1fr}aside{position:sticky;top:1em;align-self:start}
main{display:grid;grid-template-columns:1fr 1fr;gap:12px}
img{display:block;width:100%;image-rendering:pixelated}
button{cursor:pointer;font:inherit;font-size:14px;color:inherit;text-align:left;
border:1px solid #32444d;background:#18262e;border-radius:12px;padding:10px}
button:hover,button[aria-pressed=true]{border-color:#9de4ff;color:#9de4ff}
span{display:block;margin-top:8px}#panel{padding:16px;background:#263740;
border-radius:16px;box-shadow:0 12px 40px #050c1066}
@media(max-width:760px){section{display:block}aside{background:#10191f;top:0;padding:10px 0}
h2{margin:0}main{grid-template-columns:repeat(2,minmax(0,1fr))}aside p{display:none}}
</style><small>FISHBOT / 4WD V2</small><h1>OLED 像素预览</h1>
<p>合成状态 · 固件 C 渲染器 · 128 × 64 单色像素 · 未连接设备</p>
<section><aside><div id="panel"><img id="screen" alt=""></div>
<h2 id="label"></h2><p>选择场景可放大查看。按左右方向键切换。青色模拟发光效果，
每个亮点均取自原始帧。标定、运动和故障均为测试输入。</p></aside>
<main><!--tiles--></main></section>
<script>
const keys=Array.from(document.querySelectorAll("button"));
let current=0;
function show(i){
 current=(i+keys.length)%keys.length;
 keys.forEach((b,j)=>b.setAttribute("aria-pressed",j===current));
 const im=keys[current].querySelector("img"), target=document.querySelector("#screen");
 target.src=im.src;target.alt=im.alt;
 document.querySelector("#label").textContent=im.alt;
}
keys.forEach((b,i)=>b.onclick=()=>show(i));
document.onkeydown=e=>{if(e.key==="ArrowRight")show(current+1);
 if(e.key==="ArrowLeft")show(current-1)};
show(1);
</script></html>"""

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", nargs="?", type=Path, default=ROOT / "build/preview")
    parser.add_argument("--exe", type=Path, help="prebuilt C preview renderer")
    args = parser.parse_args()
    render(args.out.resolve(), args.exe)
