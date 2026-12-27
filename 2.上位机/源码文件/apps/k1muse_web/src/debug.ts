export const debugHTML = `
  <div class="panel"><h2>任务与恢复</h2>
    <div class="buttons">
      <button id="debug-refresh">读取任务状态</button>
      <button id="debug-lower">恢复下位机</button>
      <button id="debug-upper">恢复上位机</button>
      <button id="debug-origin">原点复位</button>
    </div>
    <p>将机器人手动摆回建图起点并对准原朝向后，再执行原点复位。</p>
    <pre id="debug-task">等待读取</pre>
  </div>
  <div class="panel"><h2>语音调试</h2>
    <div class="buttons"><button id="debug-wake">模拟 KWS · 使用机器人麦克风</button></div>
    <form id="debug-text-form">
      <label for="debug-text">模拟转写</label>
      <input id="debug-text" required placeholder="请把取药台上的药放回货架">
      <button type="submit">送入意图识别</button>
    </form>
    <pre id="debug-voice">等待语音状态</pre>
  </div>`;

export function debugVoice(message: { data: string }) {
  const state = JSON.parse(message.data);
  const phase = state.inference?.phase;
  const phases: Record<string, string> = { wake_wait: "等待唤醒", speech: "麦克风 VAD", asr: "ASR", intent: "意图识别" };
  return [
    `阶段 ${phases[phase] ?? phase ?? "未就绪"} · 后端 ${state.mode ?? "未知"}`,
    `转写 ${state.last_transcript || "—"}`,
    `意图 ${JSON.stringify(state.last_intent ?? null)}`,
    state.last_error?.message
  ].filter(Boolean).join("\n");
}
