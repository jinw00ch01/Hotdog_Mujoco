#!/usr/bin/env python3
"""웹 HUD 화면을 그림이나 영상으로 남긴다 (헤드리스 크롬을 DevTools 프로토콜로 부린다).

    .venv/bin/python scripts/hud_capture.py --out hud.png                       # 지금 화면 한 장
    .venv/bin/python scripts/hud_capture.py --out fire.png --unit hotdog1 \\
        --when "m => m.units.hotdog1.status.state === 4 && m.units.hotdog1.cannon.spray"   # Hotdog1 이 물을 쏘는 순간
    .venv/bin/python scripts/hud_capture.py --video hud.mp4 --start \\
        --until "m => Object.values(m.units).every(u => u.kind !== 'robot' || u.status.state === 7)"   # 시작부터 끝까지

    .venv/bin/python scripts/hud_capture.py --out hud.png --rects hud.json      # 그림과 함께 화면 요소들의 자리(JSON)

HUD 가 떠 있어야 한다 (scripts/ros_up.sh). --unit 은 처음에 볼 대상(drone, hotdog1, hotdog2)이다.
--start 는 autostart:=false 로 띄운 임무를 녹화가 시작된 뒤에 시작시킨다 (HUD 의 "임무 개시" 와 같다).
HUD 상태 m 의 모양은 ros2/hotdog_hud/hotdog_hud/hud_node.py 의 snapshot 에 있다 (m.units.<대상>.pose · status …).
영상은 실제 시간에 맞춰 찍는다: 화면을 찍는 것이 늦어지면 앞 장면을 되풀이해 넣어서 영상의 1초가 실제 1초가 되게 한다.
--times 를 주면 영상의 장면마다 그때의 모의 시간을 적어 둔다 (나중에 모의 시간으로 잘라 붙이려고).
--rects 는 그림을 찍은 직후의 화면 크기, devicePixelRatio 와 단추 · 체크 상자 · 탭 · 카드 같은 요소마다의 id, class, 글,
title, disabled · checked, getBoundingClientRect 를 JSON 으로 남긴다 (그림 위에 번호나 상자를 그릴 때 쓴다).

google-chrome 과 파이썬 websockets 패키지가 있어야 한다 (.venv 에는 mujoco-studio 를 따라 들어와 있다).
"""

import argparse
import asyncio
import base64
import json
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path


# --rects 가 자리를 적는 요소들
RECT_SELECTOR = ("button, input, label.check, #units > *, #tabs > *, #cams > *, section.card, .card-head, .tile, .stat, "
                 "#alerts > li, #floors > *, header .kv, #state, .link, .legend span, #target, #plan, #map, #cam, #seen, "
                 "#truth")
RECTS_JS = """(() => {
  const round = (v) => Math.round(v * 100) / 100;
  const rects = [];
  for (const el of document.querySelectorAll(%s)) {
    const r = el.getBoundingClientRect();
    const box = el.matches('input[type=checkbox]') ? el : el.querySelector(':scope > input[type=checkbox]');
    const style = getComputedStyle(el);
    rects.push({
      tag: el.tagName.toLowerCase(), id: el.id || '', class: typeof el.className === 'string' ? el.className : '',
      parent: el.parentElement ? el.parentElement.id || '' : '', data: Object.assign({}, el.dataset),
      text: (el.innerText || el.textContent || '').replace(/\\s+/g, ' ').trim().slice(0, 60), title: el.title || '',
      disabled: !!el.disabled, checked: box ? box.checked : null,
      visible: r.width > 0 && r.height > 0 && style.visibility !== 'hidden' && style.display !== 'none',
      x: round(r.x), y: round(r.y), width: round(r.width), height: round(r.height),
    });
  }
  return {
    url: location.href, viewport: { width: innerWidth, height: innerHeight }, devicePixelRatio,
    unit: typeof S !== 'undefined' ? S.unit : null, floor: typeof S !== 'undefined' ? S.floor : null,
    camera: typeof S !== 'undefined' ? S.cams[S.unit] || null : null,
    sim_time: typeof S !== 'undefined' && S.m ? S.m.t : null, selector: %s, rects,
  };
})()""" % (json.dumps(RECT_SELECTOR), json.dumps(RECT_SELECTOR))


async def run(args) -> int:
    try:
        import websockets
    except ImportError:
        print("파이썬 websockets 패키지가 없습니다. 저장소의 .venv 로 돌리세요: .venv/bin/python scripts/hud_capture.py")
        return 2
    chrome_bin = next((b for b in (args.chrome, "google-chrome", "chromium", "chromium-browser") if b and shutil.which(b)),
                      None)
    if chrome_bin is None:
        print("google-chrome (또는 chromium) 이 없습니다. --chrome 으로 실행 파일을 알려 주세요.")
        return 2

    profile = tempfile.mkdtemp(prefix="hotdog_hud_chrome_")
    chrome = subprocess.Popen(
        [chrome_bin, "--headless=new", "--no-first-run", "--no-default-browser-check", "--disable-extensions",
         f"--user-data-dir={profile}", "--hide-scrollbars", f"--remote-debugging-port={args.debug_port}",
         "--remote-debugging-address=127.0.0.1", f"--window-size={args.width},{args.height}", "about:blank"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    ffmpeg = None
    try:
        target = None
        for _ in range(100):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{args.debug_port}/json/list", timeout=1) as r:
                    target = next(p for p in json.loads(r.read()) if p["type"] == "page")
                break
            except (OSError, StopIteration, ValueError):
                time.sleep(0.1)
        if target is None:
            print("크롬에 붙지 못했습니다.")
            return 1
        async with websockets.connect(target["webSocketDebuggerUrl"], max_size=None) as ws:
            sent = 0

            async def call(method: str, **params):
                nonlocal sent
                sent += 1
                await ws.send(json.dumps({"id": sent, "method": method, "params": params}))
                while True:
                    msg = json.loads(await ws.recv())
                    if msg.get("id") == sent:
                        return msg.get("result", {})

            async def js(expression: str):
                r = await call("Runtime.evaluate", expression=expression, returnByValue=True, awaitPromise=True)
                return r.get("result", {}).get("value")

            async def wait_for(predicate: str, timeout: float) -> bool:
                t0 = time.monotonic()
                while time.monotonic() - t0 < timeout:
                    if await js(f"typeof S !== 'undefined' && S.m ? !!(({predicate})(S.m)) : false"):
                        return True
                    await asyncio.sleep(0.1)
                return False

            await call("Emulation.setDeviceMetricsOverride", width=args.width, height=args.height,
                       deviceScaleFactor=args.scale, mobile=False)
            await call("Page.enable")
            await call("Page.navigate", url=args.url + (f"#{args.unit}" if args.unit else ""))
            if not await wait_for("m => m.sim && Object.values(m.units).some(u => u.pose)", args.timeout):
                print(f"{args.url} 의 HUD 가 시뮬레이터의 상태를 받지 못했습니다.")
                return 1
            await asyncio.sleep(args.wait)
            for code in args.js or []:
                await js(code)
            if args.when and not await wait_for(args.when, args.timeout):
                print("--when 조건이 시간 안에 맞지 않았습니다.")
                return 1

            if args.out:
                if args.js or args.when:
                    await asyncio.sleep(0.3)
                shot = await call("Page.captureScreenshot", format="png")
                Path(args.out).write_bytes(base64.b64decode(shot["data"]))
                print(f"그림: {args.out}")
                if args.rects:
                    Path(args.rects).write_text(json.dumps(await js(RECTS_JS), ensure_ascii=False, indent=1))
                    print(f"요소 자리: {args.rects}")

            if args.video:
                w, h = int(args.width * args.scale), int(args.height * args.scale)
                ffmpeg = subprocess.Popen(
                    ["ffmpeg", "-y", "-loglevel", "error", "-f", "image2pipe", "-c:v", "mjpeg", "-r", str(args.fps),
                     "-i", "-", "-vf", f"scale={w - w % 2}:{h - h % 2}", "-c:v", "libx264", "-pix_fmt", "yuv420p",
                     "-crf", str(args.crf), str(args.video)], stdin=subprocess.PIPE)
                actions = sorted((float(t), code) for t, code in (a.split(":", 1) for a in args.at or []))
                later = sorted((float(t), code) for t, code in (a.split(":", 1) for a in args.after or []))
                times, shown = [], []
                if args.start:
                    await js("fetch('/api/command', {method: 'POST', headers: {'Content-Type': 'application/json'}, "
                             "body: JSON.stringify({command: 'start'})}).then(r => r.status)")
                t0 = time.monotonic()
                written, done_at = 0, None
                while True:
                    now = time.monotonic() - t0
                    sim = await js("typeof S !== 'undefined' && S.m ? S.m.t : -1")
                    unit = await js("typeof S !== 'undefined' ? S.unit : ''")
                    while actions and sim >= actions[0][0]:
                        await js(actions.pop(0)[1])
                    while later and now >= later[0][0]:
                        await js(later.pop(0)[1])
                    shot = await call("Page.captureScreenshot", format="jpeg", quality=args.quality)
                    jpeg = base64.b64decode(shot["data"])
                    due = int(now * args.fps) + 1                   # 지금까지 들어가 있어야 할 장면 수
                    for _ in range(max(due - written, 1)):
                        ffmpeg.stdin.write(jpeg)
                        times.append(sim)
                        shown.append(unit)
                        written += 1
                    if done_at is None:
                        if (args.duration and now >= args.duration) or (
                                args.until and await js(f"S.m ? !!(({args.until})(S.m)) : false")):
                            done_at = now
                    if done_at is not None and now >= done_at + args.tail:
                        break
                    if now > args.timeout and not args.duration:
                        print("시간 한도에 걸려 녹화를 끝냅니다.")
                        break
                    ahead = written / args.fps - (time.monotonic() - t0)
                    if ahead > 0:
                        await asyncio.sleep(ahead)
                ffmpeg.stdin.close()
                ffmpeg.wait()
                ffmpeg = None
                if args.times:
                    Path(args.times).write_text(json.dumps({"fps": args.fps, "sim": times, "unit": shown}))
                print(f"영상: {args.video}  ({written}장, {written / args.fps:.1f} 초, 초당 {args.fps:g}장)")
        return 0
    finally:
        if ffmpeg is not None:
            ffmpeg.stdin.close()
            ffmpeg.wait()
        chrome.terminate()
        try:
            chrome.wait(timeout=10)
        except subprocess.TimeoutExpired:
            chrome.kill()
        shutil.rmtree(profile, ignore_errors=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--url", default="http://127.0.0.1:8080/", help="HUD 주소")
    ap.add_argument("--unit", help="처음에 볼 대상: drone, hotdog1, hotdog2 (기본은 드론)")
    ap.add_argument("--out", type=Path, help="그림 파일 (png)")
    ap.add_argument("--rects", type=Path, help="그림을 찍은 직후의 화면 요소 자리를 적을 JSON 파일 (--out 과 함께)")
    ap.add_argument("--video", type=Path, help="영상 파일 (mp4)")
    ap.add_argument("--width", type=int, default=1600)
    ap.add_argument("--height", type=int, default=900)
    ap.add_argument("--scale", type=float, default=1.0, help="화면 배율 (2 면 가로세로 두 배로 찍힌다)")
    ap.add_argument("--wait", type=float, default=1.0, help="화면이 뜬 뒤 찍기 전에 기다리는 시간 (초)")
    ap.add_argument("--when", help="HUD 상태 m 을 받아 참이 되면 찍기 시작하는 자바스크립트 함수")
    ap.add_argument("--js", action="append", help="찍기 전에 실행할 자바스크립트 (여러 번 줄 수 있다)")
    ap.add_argument("--start", action="store_true", help="녹화를 시작하면서 임무 시작 명령을 보낸다")
    ap.add_argument("--until", help="참이 되면 녹화를 끝내는 자바스크립트 함수 (HUD 상태 m 을 받는다)")
    ap.add_argument("--duration", type=float, default=0.0, help="녹화 길이 (초). --until 대신")
    ap.add_argument("--tail", type=float, default=2.0, help="끝나는 조건이 맞은 뒤 더 찍는 시간 (초)")
    ap.add_argument("--at", action="append", metavar="T:JS", help="모의 시간 T 초에 실행할 자바스크립트 (여러 번)")
    ap.add_argument("--after", action="append", metavar="S:JS",
                    help="녹화를 시작하고 S 초 뒤에 실행할 자바스크립트 (여러 번). 단추 누르기, 보는 대상 바꾸기")
    ap.add_argument("--times", type=Path, help="영상의 장면마다 모의 시간을 적어 둘 JSON 파일")
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--quality", type=int, default=90, help="화면을 찍는 JPEG 품질")
    ap.add_argument("--crf", type=int, default=20, help="영상 압축 품질 (작을수록 좋고 크다)")
    ap.add_argument("--timeout", type=float, default=1800.0, help="조건을 기다리는 한도이자 녹화 한도 (초)")
    ap.add_argument("--chrome", help="크롬 실행 파일")
    ap.add_argument("--debug-port", type=int, default=9333, help="크롬 원격 디버깅 포트 (127.0.0.1 에만 연다)")
    args = ap.parse_args()
    if not args.out and not args.video:
        ap.error("--out 이나 --video 가운데 하나는 줘야 합니다.")
    if args.rects and not args.out:
        ap.error("--rects 는 --out 과 함께 씁니다.")
    if args.video and not (args.until or args.duration):
        ap.error("--video 에는 --until 이나 --duration 이 있어야 합니다.")
    sys.exit(asyncio.run(run(args)))


if __name__ == "__main__":
    main()
