// X68000 VGM AudioWorklet プロセッサ
//  ・WASM コア (x68.wasm) を Worklet 内でインスタンス化し、128 フレームずつ合成する
//  ・メインスレッドへは約 FLUSH フレームごとに、チャンネル別波形 / レベル / 再生位置を postMessage する
//  main → worklet: {t:'load'|'play'|'pause'|'stop'|'loop'|'seek'|'dispose', ...}
//  worklet → main: {t:'ready'|'error'|'tap', ...}
class X68Processor extends AudioWorkletProcessor {
  constructor(options) {
    super();
    this.FLUSH = 1024;                      // メインへ送る間隔 (フレーム) ≒ 21ms @48kHz (確保/送信の頻度を下げて音切れを防ぐ)
    this.dead = false;
    this.loaded = false;
    this.x = null;
    this.buf = null;                        // memory.buffer (grow で差し替わるので都度確認)
    this.nTap = 0; this.cnt = 0; this.since = 0; this.cap = 0; this.chunk = null;
    this.lastLoops = 0;
    this.lvOut = [0, 0, 0, 0, 0, 0, 0, 0, 0];
    this.gain = 0; this.target = 0;         // 出力ゲイン (再生/停止/シークで急に音量が変わるとプチッと鳴るので、短い時間で滑らかに動かす)
    this.step = 1 / (sampleRate * 0.008);   // 0 <-> 1 を 8ms で
    this.wantPlay = false; this.pend = null; // pend: フェードアウト後に実行する {k:'pause'|'stop'|'seek', s}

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
        this.gain = 0; this.target = 0; this.pend = null; this.wantPlay = false;
        this.loaded = true;
        this._views();
        break;
      }
      case 'play':
        this.wantPlay = true;
        if (this.pend && this.pend.k !== 'seek') this.pend = null;
        x.x68_play();
        if (!this.pend) this.target = 1;
        break;
      case 'pause': this.wantPlay = false; this.pend = { k: 'pause' }; this.target = 0; break;
      case 'stop': this.wantPlay = false; this.pend = { k: 'stop' }; this.target = 0; break;
      case 'loop': x.x68_set_loop(d.on ? 1 : 0); break;
      case 'seek':
        if (this.gain > 0 || this.target > 0) { this.pend = { k: 'seek', s: d.sample }; this.target = 0; }
        else x.x68_seek(d.sample);
        break;
      case 'dispose': this.dead = true; this.loaded = false; break;
    }
  }

  _flush() {
    const x = this.x, rows = this.nTap + 1, c = this.cnt, cap = this.cap;
    const data = new Float32Array(rows * c);
    for (let r = 0; r < rows; r++) data.set(this.chunk.subarray(r * cap, r * cap + c), r * c);
    const lv = this.lvOut;                   // 使い回し (postMessage はコピーして送る)
    for (let i = 0; i < 9; i++) lv[i] = this.lvV[i];
    this.port.postMessage({
      t: 'tap', rows, count: c, data, levels: lv,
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
    {
      const L = this.outL, R = this.outR, o0 = out[0], o1 = out[1];
      let g = this.gain; const t = this.target, st = this.step;
      for (let i = 0; i < n; i++) {
        if (g < t) { g += st; if (g > t) g = t; } else if (g > t) { g -= st; if (g < t) g = t; }
        o0[i] = L[i] * g;
        if (o1) o1[i] = R[i] * g;
      }
      this.gain = g;
      if (g === 0 && this.pend) {                // フェードアウト完了 → 保留していた操作を実行
        const p = this.pend; this.pend = null;
        if (p.k === 'pause') x.x68_pause();
        else if (p.k === 'stop') x.x68_stop();
        else if (p.k === 'seek') { x.x68_seek(p.s); if (this.wantPlay) this.target = 1; }
      }
    }

    if (tc > 0) {
      if (this.cnt + tc > this.cap) this._flush();
      const mb = this.maxBlock, rows = this.nTap, cap = this.cap, cnt = this.cnt;
      for (let r = 0; r < rows; r++) this.chunk.set(this.tapV.subarray(r * mb, r * mb + tc), r * cap + cnt);
      this.chunk.set(this.tapV.subarray(9 * mb, 9 * mb + tc), rows * cap + cnt);   // 最終ミックス (最後の行)
      this.cnt += tc;
    }
    this.since += n;
    if (this.since >= this.FLUSH) this._flush();
    return true;
  }
}
registerProcessor('x68-player', X68Processor);
