"""Local phone video upload and official GEM-X motion inference."""
import html
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT.parent / 'outputs/gemx/phone'
OUTPUT.mkdir(parents=True, exist_ok=True)
GPU = threading.Lock()


def reconstruct(folder):
    with GPU:
        (folder / 'status.txt').write_text('正在重建')
        command = [str(ROOT / '.venv/bin/gem-infer'), 'motion-video', '--task', 'body',
                   '--input', str(folder / 'input.mp4'), '--config', 'docs/configs/body_video_native77.yaml',
                   '--device', 'cuda', '--camera-mode', 'static', '--postprocess',
                   '--soma-assets', 'assets/soma', '--output', str(folder / 'motion.pt'),
                   '--render-dir', str(folder / 'render'), '--render-width', '640']
        try:
            with (folder / 'inference.log').open('w') as log:
                result = subprocess.run(command, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                        env={**os.environ, 'PATH': str(ROOT / '.venv/bin') + ':' + os.environ['PATH']})
            status = '完成' if result.returncode == 0 else '重建失败，请查看日志'
        except Exception as error:
            status = str(error)
        (folder / 'status.txt').write_text(status)


class Handler(BaseHTTPRequestHandler):
    def reply(self, code, data, kind='text/html; charset=utf-8'):
        self.send_response(code)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        if self.path != '/upload':
            self.reply(404, b'Unknown path')
            return
        folder = OUTPUT / uuid.uuid4().hex
        folder.mkdir()
        size = 0
        try:
            with (folder / 'input.mp4').open('wb') as output:
                chunked = self.headers.get('Transfer-Encoding', '').lower() == 'chunked'
                remaining = int(self.headers.get('Content-Length', '0'))
                while chunked or remaining:
                    count = int(self.rfile.readline(128).split(b';')[0], 16) if chunked else min(65536, remaining)
                    if count == 0:
                        if chunked:
                            self.rfile.readline()
                        break
                    size += count
                    if size > 200 * 1024 * 1024:
                        raise ValueError('视频超过 200 MB')
                    remaining_chunk = count
                    while remaining_chunk:
                        block = self.rfile.read(min(65536, remaining_chunk))
                        if not block:
                            raise ValueError('上传中断')
                        output.write(block)
                        remaining_chunk -= len(block)
                    if chunked:
                        self.rfile.read(2)
                    else:
                        remaining -= count
            if size == 0:
                raise ValueError('空视频')
        except Exception as error:
            (folder / 'status.txt').write_text(str(error))
            self.reply(400, str(error).encode(), 'text/plain; charset=utf-8')
            return
        (folder / 'status.txt').write_text('已上传，等待重建')
        threading.Thread(target=reconstruct, args=(folder,), daemon=True).start()
        self.reply(202, json.dumps({'id': folder.name}).encode(), 'application/json')

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/app.apk':
            self.reply(200, (ROOT / 'phone-app/GEM-X动作重建.apk').read_bytes(), 'application/vnd.android.package-archive')
            return
        if path.startswith('/files/'):
            file = (OUTPUT / path.removeprefix('/files/')).resolve()
            if not file.is_relative_to(OUTPUT.resolve()) or not file.is_file():
                self.reply(404, b'Not found')
                return
            kind = 'video/mp4' if file.suffix == '.mp4' else 'application/octet-stream'
            self.reply(200, file.read_bytes(), kind)
            return
        body = '<h1>GEM-X 动作重建</h1>'
        refresh = ''
        if path.startswith('/job/'):
            identifier = path.split('/')[-1]
            if len(identifier) != 32 or any(c not in '0123456789abcdef' for c in identifier):
                self.reply(404, b'Not found')
                return
            folder = OUTPUT / identifier
            status = (folder / 'status.txt').read_text() if (folder / 'status.txt').exists() else '任务不存在'
            body += '<p>' + html.escape(status) + '</p>'
            if status in ('正在重建', '已上传，等待重建'):
                refresh = '<meta http-equiv="refresh" content="5">'
            for name, label in [('overlay', '相机视角'), ('world', '全局视角')]:
                if (folder / 'render' / (name + '.mp4')).exists():
                    body += f'<h2>{label}</h2><video controls playsinline loop src="/files/{identifier}/render/{name}.mp4"></video>'
            for name, label in [('motion.pt', '下载动作参数'), ('inference.log', '查看运行日志')]:
                if (folder / name).exists():
                    body += f'<p><a href="/files/{identifier}/{name}">{label}</a></p>'
            body += '<p><a href="/">全部任务</a></p>'
        else:
            body += '<p><a href="/app.apk">下载 Android App</a></p>'
            body += '<p>使用 GEM-X 动作重建 App 录制并上传。固定手机，保持全身入镜。</p>'
            for folder in sorted(OUTPUT.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
                if folder.is_dir():
                    body += f'<p><a href="/job/{folder.name}">{folder.name[:8]}</a></p>'
        document = '<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">' + refresh + '<title>GEM-X</title><style>body{font:18px sans-serif;max-width:760px;margin:24px auto;padding:16px;background:#101827;color:#eee}a{color:#8dc9ff}video{width:100%}</style>' + body + '</html>'
        self.reply(200, document.encode())


if __name__ == '__main__':
    ThreadingHTTPServer(('0.0.0.0', 7866), Handler).serve_forever()
