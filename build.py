#!/usr/bin/env python3
"""x68.c を WASM にビルドし、index.html に埋め込まれた
   #x68-wasm (WASM の base64) と #x68-worklet (worklet.js) を更新する。

   必要: pip install ziglang   (zig cc で wasm32-wasi 向けにコンパイル。clang + wasi-libc でも可)
   使い方: python3 build.py
"""
import base64, pathlib, re, subprocess, sys

here = pathlib.Path(__file__).resolve().parent
wasm = here / 'x68.wasm'

subprocess.run([
    sys.executable, '-m', 'ziglang', 'cc', '-target', 'wasm32-wasi', '-O2', '-mexec-model=reactor',
    '-Wl,--no-entry', '-Wl,--strip-all', '-Wl,-z,stack-size=262144',
    '-o', str(wasm), str(here / 'x68.c'), '-lm',
], check=True)
print(f'x68.wasm: {wasm.stat().st_size} bytes')

b64 = base64.b64encode(wasm.read_bytes()).decode()
b64 = '\n'.join(b64[i:i + 120] for i in range(0, len(b64), 120))
worklet = (here / 'worklet.js').read_text(encoding='utf-8')
assert '</script' not in worklet

page = here / 'index.html'
html = page.read_text(encoding='utf-8')

def replace_block(html, block_id, body):
    pat = re.compile(r'(<script id="%s" type="text/plain">\n)(.*?)(\n?</script>)' % block_id, re.S)
    assert pat.search(html), f'#{block_id} が index.html に見つかりません'
    return pat.sub(lambda m: m.group(1) + body + m.group(3), html, count=1)

html = replace_block(html, 'x68-wasm', b64)
html = replace_block(html, 'x68-worklet', worklet.rstrip('\n'))
page.write_text(html, encoding='utf-8')
print('index.html を更新しました')
