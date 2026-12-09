import { mappingButtons, gestureToken, splitGesture, learnEvents, REMOTE_ACTIONS } from "./bluetooth_mapping.js";

const WORDS = {
  ko: {
    title: "블루투스 리모컨·휴대폰", close: "닫기", scan: "장치 검색 (30초)", on: "블루투스 켜기", off: "블루투스 끄기",
    help: "정차하고 크루즈를 해제한 상태에서 설정하세요. 매핑을 켜면 해당 장치의 원래 터치·키보드·볼륨 입력을 차단합니다. 차로변경은 기존 속도·측후방·조향 조건을 따릅니다. 휴대폰은 Navdy 없이 폰 내비 정보를 받는 '폰 직접' 연결용으로 페어링합니다. 통화·오디오·인터넷 공유는 되지 않습니다.",
    phoneTitle: "휴대폰 페어링 (폰 직접 연결용)",
    phoneSteps: ["휴대폰에 Navdy 브리지 앱이 깔려 있고 블루투스가 켜져 있는지 확인합니다.",
      "아래 ‘폰에서 찾기 허용 (2분)’을 누른 뒤, 휴대폰 블루투스 설정의 ‘새 기기 연결’(기기 검색)에서 이 콤마 이름을 누릅니다. 휴대폰에서 콤마가 안 보이면 반대로 합니다. 휴대폰의 ‘새 기기 연결’ 화면을 15초쯤 열어 둔 채 여기서 ‘장치 검색’을 누르고, 목록에 휴대폰 이름이 보이면 ‘페어링’을 누릅니다.",
      "휴대폰과 이 화면에 같은 6자리 숫자가 뜨면 휴대폰에서 ‘페어링’을, 여기서 ‘확인’을 30초 안에 누릅니다. 이 화면이 휴대폰에 있으면 휴대폰 창부터 누르고 돌아와 확인을 누르세요.",
      "시스템 설정의 ‘Navdy 연결 방식’을 ‘폰 직접 (Navdy 없음)’으로 두고 티맵이나 네이버지도를 켜면 몇 초 뒤 자동으로 연결됩니다."],
    visible: "폰에서 찾기 허용 (2분)", visibleStop: "찾기 허용 끄기", visibleOn: "휴대폰 블루투스에서 ‘{name}’(으)로 보입니다", seconds: "초 남음",
    phone: "휴대폰", unbonded: "페어링 정보가 저장되지 않았습니다. 다시 페어링하세요", repair: "다시 페어링",
    navdyApp: "Navdy 브리지 앱 확인됨", linkOn: "내비 연결됨 (폰 직접)", linkWait: "내비 연결 대기 중",
    modeHint: "폰 직접으로 쓰려면 시스템 설정의 ‘Navdy 연결 방식’을 ‘폰 직접 (Navdy 없음)’으로 바꾸세요.",
    pairing: "페어링 중… 상대 장치의 확인 창도 눌러 주세요", pairedPhone: "휴대폰을 페어링했습니다", pairedDone: "페어링했습니다", pairFailed: "페어링 실패",
    from: "요청한 장치", confirmCode: "휴대폰(상대 장치)에 뜬 숫자가 아래와 같으면 30초 안에 확인을 누르세요.",
    empty: "장치를 페어링 모드로 놓고 검색하세요. 기존 휴대폰에 연결되어 있다면 그 연결을 해제하세요.",
    pair: "페어링", connect: "연결", disconnect: "연결 해제", forget: "등록 해제", paired: "페어링됨", connected: "연결됨",
    profile: "입력 종류", generic: "일반 키보드 / HID", enabled: "캐럿 매핑 사용 (원래 HID 입력 차단)",
    save: "매핑 저장", saved: "저장했습니다", test: "키 등록 / 시험 시작 (120초)", stop: "시험 종료", waiting: "시험 준비 중…",
    testing: "시험 중: 차량 명령은 보내지 않습니다. 버튼을 누르면 아래에 표시됩니다. 새 키는 자동으로 목록에 추가됩니다.",
    idle: "입력 대기", blocked: "정차·크루즈 해제 상태 또는 입력 서비스가 확인되지 않아 설정할 수 없습니다.",
    grabbed: "HID 입력 독점 중", inactive: "입력 독점 대기 (연결·매핑 사용 여부 확인)", learnHelp: "먼저 입력 종류와 매핑을 저장한 뒤 시험을 시작하세요. 일반 HID는 시험 중 버튼을 눌렀다 떼어 등록합니다. 변경한 기능은 다시 저장해야 적용됩니다. Yiser-J6의 길게 누르기 지원 여부는 리모컨이 보내는 실제 입력에 따라 다릅니다.",
    none: "사용 안 함", accelCruise: "크루즈 + (accelCruise)", decelCruise: "크루즈 − (decelCruise)",
    laneLeft: "왼쪽 차로변경", laneRight: "오른쪽 차로변경", paddleDecel: "패들 감속", gapAdjustCruise: "크루즈 갭",
    up: "위", down: "아래", left: "왼쪽", right: "오른쪽", center: "중앙", "1": "1", "2": "2",
    cancel: "취소", confirm: "확인", pin: "PIN / 패스키", prompt: "페어링 확인", display: "상대 장치에 표시된 번호를 입력하거나 아래 번호를 확인하세요.",
    scanning: "검색 중", ready: "준비", unavailable: "블루투스 어댑터를 사용할 수 없습니다", noService: "입력 서비스가 실행되지 않았습니다",
    unsaved: "변경 내용을 저장하세요", sent: "차량 명령 전달", testEvent: "시험 입력", ignored: "명령 미전달", battery: "배터리",
    single: "짧게 누르기", double: "더블클릭", long: "길게 누르기", carrotCruise: "CarrotCruise (가속 제한 진입)",
    gestures: "더블클릭은 두 번의 뗌 간격이 350ms 이내일 때 인식합니다. 더블클릭을 지정한 키는 짧게 누르기도 350ms 기다립니다. ‘길게 누르기’에 기능을 지정하면 누른 채 700ms 후 실행합니다. 크루즈 +/−(10단위 동작 포함)는 이후 500ms 간격으로 반복하고, 나머지 기능은 한 번만 실행합니다. 버튼을 떼거나 연결이 끊기면 반복을 멈춥니다. 페달·핸들 버튼 조작, 크루즈 해제 또는 10초 경과 후에는 떼었다 다시 눌러야 합니다. 누름 시간을 보내지 않는 리모컨은 길게 누르기를 구분할 수 없습니다. 시험 중에는 모든 키에서 세 동작을 구분합니다.",
    multi: "여러 장치를 함께 사용할 수 있으며 장치별로 매핑을 저장합니다 (최대 16개 등록, 실제 동시 연결 수는 기기에 따라 다름). 입력은 순서대로 처리하며 400ms 지난 명령은 버립니다. 키 등록 시험은 선택한 한 장치에만 적용됩니다. 다른 활성 장치는 계속 동작합니다.",
    carrotHelp: "CarrotCruise는 기존 가속 제한 모드에 진입합니다. 다시 눌러도 해제되지 않으며 크루즈 +로 해제합니다. 실제 가속 제한은 해당 차종의 기존 지원과 CarrotCruiseDecel 설정을 따릅니다.",
    mappingOn: "매핑 켜짐", mappingOff: "매핑 꺼짐", receiving: "입력 수신 중",
    accelCruiseLong: "크루즈 + 길게 (10단위 조절)", decelCruiseLong: "크루즈 − 길게 (10단위 조절)",
    gapAdjustCruiseLong: "갭 길게 (주행 모드 순환)", lfaButton: "LFA 버튼", lfaButtonLong: "LFA 길게 (차선 모드 전환)",
    cancelCruise: "크루즈 취소", cancelLong: "취소 길게 (크루즈·조향 해제, 캔슬버튼작동모드 2면 상시 조향 켜기·끄기)",
    buttonHelp: "크루즈 +/−는 크루즈가 꺼져 있으면 기존 활성화 조건을 거쳐 켜기를 요청합니다. 버튼의 ‘길게’ 동작도 기능 목록에서 선택할 수 있습니다. 예: 리모컨 짧게 누르기 → 크루즈 + 길게. 이 경우 추가로 기다리지 않고 핸들 버튼의 롱 동작을 한 번 실행합니다. LFA와 갭의 동작은 기존 설정을 따릅니다.",
  },
  en: {
    title: "Bluetooth remotes and phones", close: "Close", scan: "Scan devices (30s)", on: "Enable Bluetooth", off: "Disable Bluetooth",
    help: "Configure while stationary with cruise disengaged. Enabling a mapping captures this device's original touch, keyboard and volume input. Lane changes retain existing speed, blind-spot and steering conditions. Phones pair for the phone direct link, which reads phone navigation without a Navdy; calls, audio and networking are not provided.",
    phoneTitle: "Pairing a phone (phone direct link)",
    phoneSteps: ["Check that the Navdy bridge app is installed on the phone and its Bluetooth is on.",
      "Press ‘Let a phone find this comma (2 min)’ below, then tap this comma's name under ‘Pair new device’ in the phone's Bluetooth settings. If the phone does not list the comma, do it the other way round: keep the phone's ‘Pair new device’ screen open for about 15 seconds while pressing ‘Scan devices’ here, then press ‘Pair’ when the phone's name appears.",
      "When the phone and this page show the same 6-digit number, press ‘Pair’ on the phone and ‘Confirm’ here within 30 seconds. If this page is on that phone, answer the phone's window first, then come back and confirm.",
      "Set ‘Navdy Connection Mode’ in the system settings to ‘Phone direct (no Navdy)’ and open TMAP or Naver; the link starts a few seconds later."],
    visible: "Let a phone find this comma (2 min)", visibleStop: "Stop being findable", visibleOn: "Phones see this comma as ‘{name}’", seconds: "s left",
    phone: "Phone", unbonded: "The pairing was not stored. Pair again", repair: "Pair again",
    navdyApp: "Navdy bridge app found", linkOn: "Navigation linked (phone direct)", linkWait: "Waiting for the navigation link",
    modeHint: "For phone direct, set ‘Navdy Connection Mode’ in the system settings to ‘Phone direct (no Navdy)’.",
    pairing: "Pairing… also answer the other device's prompt", pairedPhone: "Phone paired", pairedDone: "Paired", pairFailed: "Pairing failed",
    from: "Requested by", confirmCode: "If the phone (other device) shows the number below, press Confirm within 30 seconds.",
    empty: "Put your device in pairing mode and scan. Disconnect it from its previous phone if needed.",
    pair: "Pair", connect: "Connect", disconnect: "Disconnect", forget: "Forget", paired: "Paired", connected: "Connected",
    profile: "Input profile", generic: "Generic keyboard / HID", enabled: "Use Carrot mapping (capture original HID input)",
    save: "Save mapping", saved: "Saved", test: "Learn / test keys (120s)", stop: "End test", waiting: "Preparing test…",
    testing: "Test mode: no vehicle commands. Press and release a button to see it below. New keys are added to the list automatically.",
    idle: "Waiting for input", blocked: "Setup requires a fresh stationary, disengaged state and the input service.",
    grabbed: "Exclusive HID capture active", inactive: "Waiting for HID capture (check connection and mapping)",
    learnHelp: "Save the input profile and mapping before testing. Press and release each generic HID button during the test to learn it. Save again to apply edited actions. Long-press support on Yiser-J6 depends on the events reported by the remote.",
    none: "No action", accelCruise: "Cruise + (accelCruise)", decelCruise: "Cruise − (decelCruise)", laneLeft: "Lane change left", laneRight: "Lane change right",
    paddleDecel: "Paddle deceleration", gapAdjustCruise: "Cruise gap", up: "Up", down: "Down", left: "Left", right: "Right", center: "Center", "1": "1", "2": "2",
    cancel: "Cancel", confirm: "Confirm", pin: "PIN / passkey", prompt: "Pairing confirmation", display: "Enter the code shown on the other device, or verify the code below.",
    scanning: "Scanning", ready: "Ready", unavailable: "Bluetooth adapter unavailable", noService: "Input service is not running",
    unsaved: "Save your changes", sent: "Vehicle command sent", testEvent: "Test input", ignored: "Command not sent", battery: "Battery",
    single: "Short press", double: "Double click", long: "Long press", carrotCruise: "CarrotCruise (enter acceleration limit)",
    gestures: "Double clicks require releases within 350ms. Assigning a double click delays the short press by 350ms. An assigned Long press fires after holding for 700ms. Cruise +/− (including 10-step actions) then repeat every 500ms; other actions fire once. Release or disconnection stops repetition. After a pedal or steering-wheel button input, cruise disengagement, or 10 seconds, release and press again. Remotes that do not report hold duration cannot distinguish long presses. Test mode recognizes all three gestures on every key.",
    multi: "Use multiple devices with separate mappings (up to 16 saved; simultaneous connections depend on hardware). Commands are processed in order and expire after 400ms. Learning tests only the selected device; other enabled devices continue operating.",
    carrotHelp: "CarrotCruise enters the existing acceleration-limiting mode. Repeating it keeps the mode on; Cruise + exits it. Actual limiting follows existing vehicle support and CarrotCruiseDecel.",
    mappingOn: "Mapping on", mappingOff: "Mapping off", receiving: "Receiving input",
    accelCruiseLong: "Cruise + long (10-step adjustment)", decelCruiseLong: "Cruise − long (10-step adjustment)",
    gapAdjustCruiseLong: "Gap long (cycle driving mode)", lfaButton: "LFA button", lfaButtonLong: "LFA long (toggle lane-line mode)",
    cancelCruise: "Cancel cruise", cancelLong: "Cancel long (cruise and lateral off; Cancel Button Mode 2: switch Always Lateral)",
    buttonHelp: "Cruise +/− request engagement through existing checks when cruise is off. Native long-button actions are separate choices: for example, a short remote press can run Cruise + long once, with no additional hold delay. LFA and gap actions follow existing settings.",
  },
};
const NAVDY_PHONE_UUID = "1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e";   // the phone bridge app's service (navdy/phone_link.py)
const isPhone = (device) => device.icon === "phone";
const hasNavdyApp = (device) => (device.uuids || []).some(uuid => String(uuid).toLowerCase() === NAVDY_PHONE_UUID);
const DEFAULTS = { up: "accelCruise", down: "decelCruise", left: "laneLeft", right: "laneRight", center: "paddleDecel", "1": "gapAdjustCruise", "2": "none" };
const ACTIONS = REMOTE_ACTIONS;
let dialog, state, selected, draft, timer, devicesSignature, busy = false, promptId, dirty = false;
const t = (key) => WORDS[typeof LANG !== "undefined" && LANG === "ko" ? "ko" : "en"][key] || key;
const actionLabel = (action) => t(action === "cancel" ? "cancelCruise" : action);
const tokenLabel = (token) => { const [base, gesture] = splitGesture(token); return `${t(base)} · ${t(gesture)}`; };
let seenEvents = new Set();
const element = (tag, text, className) => { const e = document.createElement(tag); if (text != null) e.textContent = text; if (className) e.className = className; return e; };
const part = (id) => dialog.querySelector(`[data-bt="${id}"]`);
const region = (id, tag = "div") => { const e = element(tag); e.dataset.bt = id; return e; };
function button(label, action, mutation = true) {
  const e = element("button", t(label), "btn"); e.type = "button";
  if (mutation) e.dataset.mutation = "true";
  e.onclick = mutation ? () => run(action) : action; return e;
}
async function api(operation, data) {
  const response = await fetch(`/api/bluetooth${operation ? `/${operation}` : ""}`, operation ? {
    method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(data || {}),
  } : { cache: "no-store" });
  if (!response.ok) throw new Error(await response.text());
  return response.json();
}
async function run(action) {
  if (busy) return;
  busy = true; lock(); part("error").textContent = "";
  try { await action(); await refresh(); } catch (error) { part("error").textContent = error.message; }
  finally { busy = false; lock(); }
}
function lock() {
  dialog?.querySelectorAll('[data-mutation="true"]').forEach(e => { e.disabled = busy || !state?.runtime?.stationary; });
}
function selectDevice(device) {
  if (dirty) { part("error").textContent = t("unsaved"); return; }
  selected = device.address;
  const stored = state.config.devices[selected];
  draft = stored ? structuredClone(stored) : { name: device.name, profile: /yiser-j6/i.test(device.name) ? "yiser-j6" : "generic", enabled: false, mapping: {} };
  if (!stored && draft.profile === "yiser-j6") draft.mapping = { ...DEFAULTS };
  dirty = false;
  seenEvents = new Set((state.runtime.recent_events || []).map(e => e.id)); renderEditor();
}
function renderEditor() {
  const editor = part("editor"); editor.replaceChildren(); if (!draft) return;
  editor.append(element("h3", `${draft.name || selected} · ${selected}`));
  const label = element("label", t("profile")), select = element("select");
  for (const [value, text] of [["yiser-j6", "Yiser-J6"], ["generic", t("generic")]]) { const option = element("option", text); option.value = value; select.append(option); }
  select.value = draft.profile; select.dataset.mutation = "true";
  select.onchange = () => { draft.profile = select.value; draft.mapping = select.value === "yiser-j6" ? { ...DEFAULTS } : {}; dirty = true; renderEditor(); };
  label.append(select); editor.append(label);
  const enabledLabel = element("label"), enabled = element("input"); enabled.type = "checkbox"; enabled.checked = draft.enabled; enabled.dataset.mutation = "true";
  enabled.onchange = () => { draft.enabled = enabled.checked; dirty = true; }; enabledLabel.append(enabled, document.createTextNode(t("enabled"))); editor.append(enabledLabel);
  const rows = region("mapping"); editor.append(rows); renderMappings();
  const actions = element("div", null, "bt-actions");
  actions.append(button("save", async () => {
    await api("device-config", { address: selected, device: draft });
    dirty = false; part("notice").textContent = t("saved");
  }), button("test", async () => {
    if (dirty || !state.config.devices[selected]) throw new Error(t("unsaved"));
    seenEvents = new Set((state.runtime.recent_events || []).map(e => e.id));
    await api("learn", { address: selected, enabled: true }); part("notice").textContent = t("waiting");
  }), button("stop", async () => { await api("learn", { address: selected, enabled: false }); }));
  editor.append(actions, element("p", t("learnHelp")), element("p", t("gestures")), element("p", t("buttonHelp")), element("p", t("carrotHelp")), region("notice"), region("capture"), region("event", "output")); lock();
}
function renderMappings() {
  const rows = part("mapping"); rows.replaceChildren();
  for (const base of mappingButtons(draft.mapping)) {
    const row = element("fieldset", null, "bt-mapping-row"); row.append(element("legend", t(base)));
    for (const gesture of ["single", "double", "long"]) {
      const token = gestureToken(base, gesture), label = element("label", t(gesture)), select = element("select"); select.dataset.mutation = "true";
      select.setAttribute("aria-label", tokenLabel(token));
      for (const value of ACTIONS) { const option = element("option", actionLabel(value)); option.value = value; select.append(option); }
      select.value = draft.mapping[token] || "none"; select.onchange = () => { draft.mapping[token] = select.value; dirty = true; };
      label.append(select); row.append(label);
    }
    rows.append(row);
  }
  lock();
}
function renderDevices() {
  const devices = [...state.devices].sort((a, b) => Number(b.paired) - Number(a.paired) || Number(isPhone(b)) - Number(isPhone(a))
    || a.address.localeCompare(b.address));
  const link = state.navdy?.phoneLink, mode = state.navdy?.mode;
  const signature = JSON.stringify({ mode, linked: !!link?.connected, devices: devices.map((device) => {
    const { address, name, paired, bonded, connected, battery, icon } = device;
    return { address, name, paired, bonded, connected, battery, icon, app: hasNavdyApp(device),
      enabled: state.config.devices[address]?.enabled, grabbed: state.runtime.grabbed?.includes(address) };
  }) });
  if (signature === devicesSignature) return;
  devicesSignature = signature;
  const list = part("devices"); list.replaceChildren();
  if (!state.devices.length) list.append(element("p", t("empty")));
  for (const device of devices) {
    const card = element("div", null, "bt-device"), name = element("strong", device.name || device.address);
    const phone = isPhone(device), unbonded = device.paired && device.bonded === false;
    card.append(name, element("div", [device.address, phone && t("phone"), device.connected ? t("connected") : device.paired ? t("paired") : "",
      device.battery != null && `${t("battery")} ${device.battery}%`].filter(Boolean).join(" · ")));
    // Paired without a stored link key (an adapter that was not pairable): gone after a disconnect or reboot.
    if (unbonded) card.append(element("div", t("unbonded"), "bt-warning"));
    if (phone && device.paired) {
      const linked = mode === 3 && link?.connected && device.connected;
      card.append(element("div", [hasNavdyApp(device) && t("navdyApp"), mode === 3 ? t(linked ? "linkOn" : "linkWait") : t("modeHint")].filter(Boolean).join(" · ")));
    }
    if (state.config.devices[device.address]) card.append(element("div", `${t(state.config.devices[device.address].enabled ? "mappingOn" : "mappingOff")}${state.runtime.grabbed?.includes(device.address) ? ` · ${t("receiving")}` : ""}`));
    const actions = element("div", null, "bt-actions");
    if (!device.paired || unbonded) actions.append(button(unbonded ? "repair" : "pair", () => api("pair", { address: device.address })));
    if (device.paired) {
      // A phone has no input profile to connect or map; the Navdy phone link connects to it by itself.
      if (!phone) actions.append(button(device.connected ? "disconnect" : "connect", () => api(device.connected ? "disconnect" : "connect", { address: device.address })));
      actions.append(button("forget", async () => {
        await api("forget", { address: device.address });
        if (selected === device.address) { selected = draft = null; renderEditor(); }
      }));
      if (!phone) actions.append(button("profile", () => selectDevice(device), false));
    }
    card.append(actions); list.append(card);
  }
}
function renderPrompt() {
  const prompt = state.prompt;
  if ((prompt?.id || null) === promptId) return;
  promptId = prompt?.id || null; const box = part("prompt"); box.replaceChildren();
  if (!prompt) return;
  box.append(element("h3", t("prompt")));
  if (prompt.name || prompt.address) box.append(element("p", `${t("from")}: ${[prompt.name, prompt.address && `(${prompt.address})`].filter(Boolean).join(" ")}`));
  box.append(element("p", t(prompt.kind === "RequestConfirmation" ? "confirmCode" : "display")), element("strong", prompt.value));
  let input;
  if (["RequestPinCode", "RequestPasskey"].includes(prompt.kind)) {
    input = element("input"); input.placeholder = t("pin"); input.setAttribute("aria-label", t("pin")); input.maxLength = prompt.kind === "RequestPasskey" ? 6 : 16; box.append(input);
  }
  if (!prompt.kind.startsWith("Display")) box.append(button("confirm", () => api("answer", { id: prompt.id, value: input ? input.value : true })));
  box.append(button("cancel", () => api("cancel")));
}
async function refresh() {
  if (!dialog?.open) return;
  state = await api();
  part("status").textContent = !state.runtime.stationary ? t("blocked") : state.available ? (state.adapters.some(a => a.discovering) ? t("scanning") : t("ready")) : t("unavailable");
  part("radio").textContent = t(state.radioEnabled ? "off" : "on");
  const left = state.visible || 0;
  part("visible").textContent = left > 0 ? `${t("visibleStop")} (${left}${t("seconds")})` : t("visible");
  part("findable").textContent = left > 0 ? t("visibleOn").replace("{name}", state.adapters?.[0]?.name || "comma") : "";
  const pair = state.pair || {};
  part("pairstate").textContent = pair.state === "pairing" ? t("pairing") : pair.state === "paired" ? t(pair.phone ? "pairedPhone" : "pairedDone")
    : pair.state === "error" ? t("pairFailed") : "";
  part("service").textContent = [state.error, !state.runtime.alive && t("noService"), ...Object.values(state.runtime.errors || {}), state.pair?.error].filter(Boolean).join(" · ");
  renderDevices(); renderPrompt();
  const learning = state.runtime.learning;
  if (draft) {
    part("capture").textContent = (state.runtime.grabbed || []).includes(selected) ? t("grabbed") : t("inactive");
    part("notice").textContent = learning?.address === selected ? `${t("testing")} (${Math.max(0, Math.ceil(learning.until - state.runtime.time))}s)` : dirty ? t("unsaved") : "";
    const events = state.runtime.recent_events || (state.runtime.last_event ? [state.runtime.last_event] : []);
    const fresh = events.filter(e => e.address === selected && !seenEvents.has(e.id));
    for (const event of fresh) {
      seenEvents.add(event.id);
      part("event").textContent = `${tokenLabel(event.button)} → ${actionLabel(event.action)} · ${t(event.reason === "test" ? "testEvent" : event.emitted ? "sent" : "ignored")}`;
    }
    if (learning?.address === selected && learnEvents(draft.mapping, fresh)) { dirty = true; renderMappings(); }
    if (seenEvents.size > 256) seenEvents = new Set(events.map(e => e.id));
  }
  lock();
}
function open() {
  if (dialog?.open) return;
  dialog?.remove(); state = selected = draft = promptId = devicesSignature = null; dirty = false; seenEvents = new Set();
  dialog = element("dialog", null, "carrot-bt-dialog"); dialog.setAttribute("aria-label", t("title"));
  const header = element("div", null, "bt-actions"); header.append(element("h2", t("title")), button("close", () => dialog.close(), false));
  const actions = element("div", null, "bt-actions"), radio = button("on", () => api("radio", { enabled: !state.radioEnabled })); radio.dataset.bt = "radio";
  const visible = button("visible", () => api("visible", { enabled: !(state.visible > 0) })); visible.dataset.bt = "visible";
  actions.append(radio, visible, button("scan", () => api("scan")), button("cancel", () => api("cancel")));
  const guide = element("details", null, "bt-phone-guide"), steps = element("ol");
  for (const step of t("phoneSteps")) steps.append(element("li", step));
  guide.append(element("summary", t("phoneTitle")), steps);
  dialog.append(header, element("p", t("help")), element("p", t("multi")), guide, region("status"), region("service"), region("findable"), region("pairstate"),
    region("error"), actions, region("prompt"), region("devices"), region("editor"));
  part("error").setAttribute("role", "alert"); part("status").setAttribute("role", "status");
  dialog.addEventListener("close", () => { clearTimeout(timer); /* Test expiry is explicit; closing never silently re-enables commands. */ });
  document.body.append(dialog); dialog.showModal(); lock();
  let pollFailed = false;
  const poll = async () => {
    try { await refresh(); if (pollFailed) part("error").textContent = ""; pollFailed = false; }
    catch (error) { pollFailed = true; part("error").textContent = error.message; }
    finally { if (dialog.open) timer = setTimeout(poll, 1000); }
  }; poll();
}
globalThis.CarrotBluetooth = { init() { const button = document.getElementById("btnToolsBluetooth"); if (button) { const label = document.getElementById("toolsBluetoothLabel"); if (label) label.textContent = t("title"); else button.textContent = t("title"); button.onclick = open; } } };
