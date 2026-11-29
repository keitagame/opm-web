// X68000 VGM AudioWorklet プロセッサ
//  ・WASM コア (x68.wasm) を Worklet 内でインスタンス化し、128 フレームずつ合成する
//  ・メインスレッドへは約 FLUSH フレームごとに、チャンネル別波形 / レベル / 再生位置を postMessage する
//  main → worklet: {t:'load'|'play'|'pause'|'stop'|'loop'|'seek'|'dispose', ...}
//  worklet → main: {t:'ready'|'error'|'tap', ...}
class X68Processor extends AudioWorkletProcessor {
  constructor(options) {
    super();
    this.FLUSH = 2048;                      // メインへ送る間隔 (フレーム) ≒ 43ms @48kHz。送信回数と GC を減らして音切れを防ぐ
    this.dead = false;
    this.loaded = false;
    this.x = null;
    this.buf = null;                        // memory.buffer (grow で差し替わるので都度確認)
    this.nTap = 0; this.cnt = 0; this.since = 0; this.cap = 0; this.chunk = null;
    this.lastLoops = 0;

    const bytes = options.processorOptions.wasm;
    this.ready = WebAssembly.instantiate(bytes, {}).then(({ instance }) => {
      this.x = instance.exports;
      if (this.x._initialize) this.x._initialize();
      this.x.x68_init();
      this.maxBlock = this.x.x68_max_block();
      this.port.postMessage({ t: 'ready' });
    }).catch((err) => {
      this.port.postMessage({ t: 'error', message: 'WASM の初期化に失敗: ' + (err && err.message) });
    });
    this.port.onmessage = (e) => { this.ready.then(() => this._onMessage(e.data)); };
  }

  _views() {
    const x = this.x, b = x.memory.buffer;
    if (b === this.buf) return;
    this.buf = b;
    const mb = this.maxBlock;
    this.outL = new Float32Array(b, x.x68_out_l(), mb);
    this.outR = new Float32Array(b, x.x68_out_r(), mb);
    this.tapV = new Float32Array(b, x.x68_tap(), 10 * mb);
    this.lvV = new Float64Array(b, x.x68_levels(), 9);
  }

  _onMessage(d) {
    const x = this.x;
    if (!x) return;
    switch (d.t) {
      case 'load': {
        const n = d.evType.length;
        if (!x.x68_ev_alloc(n)) { this.port.postMessage({ t: 'error', message: 'イベント用メモリを確保できません' }); return; }
        const b = x.memory.buffer;               // alloc で grow した後の buffer を取り直す
        new Float64Array(b, x.x68_ev_t(), n).set(d.evT);
        new Uint8Array(b, x.x68_ev_type(), n).set(d.evType);
        new Uint8Array(b, x.x68_ev_addr(), n).set(d.evAddr);
        new Uint8Array(b, x.x68_ev_data(), n).set(d.evData);
        x.x68_load(sampleRate, d.c2151, d.cMsm, d.msmFlags | 0, d.total, d.loopOffset);
        this.nTap = x.x68_tap_channels();
        this.cap = this.FLUSH + this.maxBlock;
        this.chunk = new Float32Array((this.nTap + 1) * this.cap);
        this.cnt = 0; this.since = 0; this.lastLoops = 0;
        this.loaded = true;
        this._views();
        break;
      }
      case 'play': x.x68_play(); break;
      case 'pause': x.x68_pause(); break;
      case 'stop': x.x68_stop(); break;
      case 'loop': x.x68_set_loop(d.on ? 1 : 0); break;
      case 'seek': x.x68_seek(d.sample); break;
      case 'dispose': this.dead = true; this.loaded = false; break;
    }
  }

  _flush() {
    const x = this.x, rows = this.nTap + 1, c = this.cnt, cap = this.cap, ch = this.chunk;
    const total = rows * c;
    const data = new Float32Array(total + 9);                // 波形 (チャンネルごとに連続) + 末尾にレベル 9 個
    for (let r = 0; r < rows; r++) {
      const s = r * cap, d = r * c;
      for (let i = 0; i < c; i++) data[d + i] = ch[s + i];
    }
    for (let i = 0; i < 9; i++) data[total + i] = this.lvV[i];
    this.port.postMessage({
      t: 'tap', rows, count: c, data,
      cur: x.x68_cur(), flags: x.x68_flags(), loops: x.x68_loops(),
    }, [data.buffer]);
    this.cnt = 0; this.since = 0;
  }

  process(inputs, outputs) {
    if (this.dead) return false;
    if (!this.loaded) return true;               // 出力は 0 のまま
    const x = this.x, out = outputs[0], n = out[0].length;
    const tc = x.x68_render(n);
    this._views();
    // ※ process() 内ではオブジェクトを作らない (GC による処理落ち = 音切れを避ける)
    const o0 = out[0], o1 = out[1], oL = this.outL, oR = this.outR;
    for (let i = 0; i < n; i++) o0[i] = oL[i];
    if (o1) for (let i = 0; i < n; i++) o1[i] = oR[i];

    if (tc > 0) {
      if (this.cnt + tc > this.cap) this._flush();
      const mb = this.maxBlock, rows = this.nTap, cap = this.cap, cnt = this.cnt, tv = this.tapV, ck = this.chunk;
      for (let r = 0; r < rows; r++) {
        const s = r * mb, d = r * cap + cnt;
        for (let i = 0; i < tc; i++) ck[d + i] = tv[s + i];
      }
      const s = 9 * mb, d = rows * cap + cnt;                // 最終ミックス (最後の行)
      for (let i = 0; i < tc; i++) ck[d + i] = tv[s + i];
      this.cnt += tc;
    }
    this.since += n;
    if (this.since >= this.FLUSH) this._flush();
    return true;
  }
}
registerProcessor('x68-player', X68Processor);
