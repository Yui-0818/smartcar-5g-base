async function postJson(url, body = {}) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  return res.json();
}

async function refreshStatus() {
  const res = await fetch("/api/status");
  const data = await res.json();
  const badge = document.getElementById("status-badge");
  const task = data.bridge?.active_task;
  badge.textContent = task ? `运行中: ${task}` : `待命 (${data.bridge?.link_mode || "ssh"})`;

  const container = document.getElementById("extensions-actions");
  container.innerHTML = "";
  for (const act of data.extensions?.actions || []) {
    const btn = document.createElement("button");
    btn.textContent = act.label;
    btn.title = act.description;
    btn.onclick = async () => {
      const out = await postJson(`/api/extensions/${act.action_id}`, {});
      document.getElementById("ext-out").textContent = JSON.stringify(out, null, 2);
    };
    container.appendChild(btn);
  }
}

async function loadConfig() {
  const res = await fetch("/api/config");
  const data = await res.json();
  document.getElementById("cfg-editor").value = JSON.stringify(data.configs, null, 2);
  document.getElementById("cfg-msg").textContent = "已加载最新配置";
}

async function saveConfig() {
  try {
    const configs = JSON.parse(document.getElementById("cfg-editor").value);
    const out = await postJson("/api/config", { configs });
    document.getElementById("cfg-msg").textContent = out.ok
      ? out.message
      : `${out.message}: ${(out.errors || []).join("; ")}`;
  } catch (e) {
    document.getElementById("cfg-msg").textContent = `JSON 语法错误: ${e.message}`;
  }
}

async function triggerEstop() {
  const out = await postJson("/api/task/estop");
  document.getElementById("health-out").textContent = JSON.stringify(out, null, 2);
  refreshStatus();
}

document.getElementById("btn-estop").onclick = triggerEstop;
document.getElementById("btn-health").onclick = async () => {
  const out = await postJson("/api/health");
  document.getElementById("health-out").textContent = out.output || JSON.stringify(out, null, 2);
  refreshStatus();
};
document.getElementById("btn-build").onclick = async () => {
  const out = await postJson("/api/build");
  document.getElementById("health-out").textContent = out.output || JSON.stringify(out, null, 2);
};
document.getElementById("btn-remote").onclick = async () => {
  const out = await postJson("/api/task/remote");
  document.getElementById("health-out").textContent = JSON.stringify(out, null, 2);
  refreshStatus();
};
document.getElementById("btn-probe").onclick = async () => {
  const out = await postJson("/api/task/pwm_probe");
  document.getElementById("health-out").textContent = JSON.stringify(out, null, 2);
  refreshStatus();
};
document.getElementById("btn-runner").onclick = async () => {
  const mode = document.getElementById("runner-mode").value;
  const out = await postJson("/api/task/runner", { mode });
  document.getElementById("health-out").textContent = JSON.stringify(out, null, 2);
  refreshStatus();
};
document.getElementById("btn-load-cfg").onclick = loadConfig;
document.getElementById("btn-save-cfg").onclick = saveConfig;

window.addEventListener("keydown", (e) => {
  if (e.key === "Escape") triggerEstop();
});

const logBox = document.getElementById("log-box");
const es = new EventSource("/api/logs/stream");
es.onmessage = (ev) => {
  logBox.textContent += JSON.parse(ev.data) + "\n";
  logBox.scrollTop = logBox.scrollHeight;
};

refreshStatus();
loadConfig();
