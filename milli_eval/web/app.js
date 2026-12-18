"use strict";
const $ = id => document.getElementById(id);
const {summary: report, episodes, titles, rules} = JSON.parse($("data").textContent);
const nav = [...document.querySelectorAll("nav a")];
const panes = [];
let zh = navigator.language.toLowerCase().startsWith("zh");
let row, now = 0, duration = 0, playing = false, frame = 0, start = 0;
const tr = (en, cn) => zh ? cn : en;
const label = s => tr(...s.split("|"));
const word = (id, value) => $(id).textContent = value;
const node = (name, body, style) => {
  const el = document.createElement(name);
  if (body != null) el.textContent = body;
  if (style) el.className = style;
  return el;
};
function link(href, title) {
  const el = node("a", title);
  el.href = href;
  el.target = "_blank";
  el.rel = "noopener noreferrer";
  return el;
}
function button(title, fn) {
  const el = node("button", title, "txt");
  el.onclick = fn;
  return el;
}
function icon(name) {
  const ns = "http://www.w3.org/2000/svg";
  const svg = document.createElementNS(ns, "svg");
  const use = document.createElementNS(ns, "use");
  use.setAttribute("href", "#i-"+name);
  svg.classList.add("ico");
  svg.setAttribute("aria-hidden", "true");
  svg.append(use);
  return svg;
}
function title(task) {
  return ({
    "rj45": tr("RJ45 cable insertion","RJ45 网线插接"),
    "usb-c": tr("USB-C insertion","USB-C 接口插接"),
    "usb-a": tr("USB-A insertion","USB-A 接口插接"),
    "icsp": tr("ICSP pin header","ICSP 排针安装"),
    "earbuds": tr("Earbud docking","耳机归位"),
    "lens": tr("Lens mounting","镜头安装"),
    "binder": tr("Ring binder","活页夹装订"),
    "stapler": tr("Stapler reload","订书机装钉"),
    "zipper": tr("Zipper engagement","拉链接合"),
    "lint-filter": tr("Lint filter","滤网装回"),
    "m3-insert": tr("M3 screw placement","M3 螺钉半插"),
    "m3-drive": tr("M3 tightening","M3 螺钉锁紧"),
    "m3-loosen": tr("M3 loosening","M3 螺钉松脱")
  })[task] || (titles[task] && tr(...titles[task])) || task.replace(/[-_]/g," ").replace(/^\w/, ch => ch.toUpperCase());
}
function camera(id) {
  return ({
    "": tr("Global","固定全景"), head:tr("Head","头部"), left_wrist:tr("Left wrist","左腕"),
    right_wrist:tr("Right wrist","右腕"), wrist:tr("Wrist","手腕")
  })[id] || id;
}
const profile = id => ({"diagnostic":tr("Diagnostic","诊断"), example:tr("Example","示例"),
  "full-budget":tr("Full budget","完整预算")})[id] || id || "—";
const stateName = s => ({
  PASS:tr("Passed","通过"), FAIL:tr("Failed","未通过"), NOT_REACHED:tr("Not reached","未到达"),
  UNKNOWN:tr("Unknown","缺证据"), INVALID:tr("Invalid","无效"), "N/A":tr("N/A","不适用")
})[s] || s;
function outcome(v) {
  if (v.score_status !== "scored") {
    return ({pending:tr("Pending","未执行"), error:tr("Run error","运行异常"),
      invalid:tr("Invalid evidence","记录异常"), interrupted:tr("Interrupted","中断")})[v.score_status] || "—";
  }
  if (v.v2 && v.strict == null) return stateName(v.v2.strict);
  if (v.split === "fault") return v.strict ? tr("Invalid accepted","缺陷件装入") : tr("Invalid rejected","缺陷件未装入");
  return v.strict ? tr("Passed","通过") : tr("Failed","未通过");
}
const badge = v => v.strict === null || v.split === "fault" ? "pill" : v.strict ? "good" : "fail";
const yes = value => value == null ? "—" : value ? tr("Yes","是") : tr("No","否");
const decimal = value => Number.isFinite(value) ? value.toFixed(2) : "—";
const mediaStatus = v => ({complete:tr("Complete","齐全"),partial:tr("Partial","部分"),
  missing:tr("Missing","缺失")})[v.video_status];
const posture = key => ({home:tr("Home","待机起步"), ready:tr("Pre-grasp","预抓取起步"),
  handoff:tr("Handoff","交接起步")})[key] || key;
const observation = key => ({rgb_proprio:tr("RGB + proprioception","图像与本体感知"),rgb:tr("RGB","仅图像"),
  proprio:tr("Proprioception","仅本体感知"),state:tr("Privileged state","特权状态")})[key] || key;
const ending = v => ({truncated:v.budget === "diagnostic" ? tr("Diagnostic limit","到达诊断步数") :
  tr("Budget reached","达到预算"), terminated:tr("Terminated","任务结束"),timeout:tr("Timeout","超时"),
  interrupted:"",unknown:"",rollout_error:"",invalid_record:""})[v.end_reason];
const robot = v => [v.robot === "ac" ? "AC-One" : v.robot,
  ({left:tr("Left","左臂"),right:tr("Right","右臂")})[v.arm] || v.arm].filter(Boolean).join(" ");
const pad = n => String(n).padStart(2,"0");
const clock = t => pad(Math.floor(t/60)) + ":" + pad(Math.floor(t)%60) + "." + pad(Math.floor(t*100+1e-6)%100);
const percent = value => value == null ? "—" : (value*100).toFixed(1)+"%";
const rate = g => percent(g.strict_rate);
const dimensions = {mounting:"Mounting|安装", insertion:"Insertion|插接", locking:"Locking|锁紧",
  loosening:"Loosening|松脱", inspection:"Inspection|检验"};
const domain = v => ({industrial:tr("Industrial","工业"), everyday:tr("Everyday","生活")})[v.domain];
const na = () => tr("N/A","不适用");
function skills(v) {
  const list = node("dl",null,"skills");
  for (const [key,name] of Object.entries(dimensions)) {
    const value = v.dimensions[key], item = node("div");
    const status = v.v2 ? stateName(v.v2.groups[key]) : value === undefined ? na() : value === null ? tr("No evidence","缺证据") :
      value ? tr("Passed","通过") : tr("Failed","未通过");
    const score = v.points?.dimension_scores[key];
    item.append(node("dt",label(name)),node("dd",score == null ? status : decimal(score)+" · "+status,
      value == null ? "hint" : value ? "good" : "fail"));
    list.append(item);
  }
  return list;
}
function skillScores() {
  const groups = report.milli?.groups;
  $("milli").hidden = !groups?.length;
  if (!groups?.length) return;
  word("milli-version",report.milli.version);
  const cols = ["Variant · Robot / Protocol|版本 · 本体 / 协议","Scored / Planned|已评分 / 计划","Overall|综合",
    ...Object.values(dimensions)];
  if (rules) {
    cols[2] = "Strict SR|严格成功率";
    cols.push("MILLI / 100|MILLI 综合分");
  }
  $("milli-cols").replaceChildren(...cols.map(name => node("th",label(name))));
  const tasks = n => n+tr(n === 1 ? " task" : " tasks"," 项任务");
  $("milli-rows").replaceChildren();
  for (const [gi,g] of groups.entries()) {
    const graded = report.scorecard?.groups[gi];
    const line = node("tr"), group = node("th",[g.variant,robot(g)].filter(Boolean).join(" · "));
    group.scope = "row";
    group.append(node("small", [g.method,g.protocol,graded?.stride && tr("Stride ","采样间隔 ")+graded.stride].filter(Boolean).join(" · ")));
    if (g.unresolved_protocol)
      group.append(node("small",tr("Unknown protocol for missing runs","缺失回合协议不明"),"missing"));
    const coverage = node("td",g.scored+" / "+g.planned);
    coverage.append(node("small",tasks(g.task_count)));
    line.append(group,coverage);
    for (const metric of [g.overall,...Object.keys(dimensions).map(k => g.dimensions[k])]) {
      const cell = node("td");
      if (!metric?.eligible) cell.append(node("span",na(),"hint"));
      else {
        cell.append(node("b",percent(metric.rate)),node("small",tasks(metric.eligible)));
        if (metric.not_reached) cell.append(node("small",metric.not_reached+tr(" not reached"," 未到达")));
        if (metric.invalid) cell.append(node("small",metric.invalid+tr(" invalid"," 无效")));
        const missing = metric.unknown ?? metric.missing;
        if (missing) cell.append(node("small",tr(missing+" unknown","缺证据 "+missing+" 回合"),"missing"));
        if (metric.not_reached && metric.reached) cell.append(node("small",
          tr("Once reached ","到达后 ")+percent(metric.reached_rate)));
      }
      line.append(cell);
    }
    if (rules) {
      const cell = node("td");
      cell.append(node("b",decimal(graded ? graded.milli_score : g.milli_score)),node("small",tr("Native SR ","原生成功率 ")+percent(g.native_overall.rate)));
      line.append(cell);
    }
    $("milli-rows").append(line);
  }
}

function currentRequest() {
  const q = row.requests;
  let lo = 0, hi = q.length;
  while (lo < hi) {
    const mid = (lo+hi) >> 1;
    if (q[mid][0] <= Math.round(now*1e6)) lo = mid+1; else hi = mid;
  }
  return lo-1;
}
function sync(seek) {
  const index = currentRequest(), req = row.requests[index];
  $("progress").value = now;
  $("progress").style.setProperty("--pos", (duration ? now/duration*100 : 0)+"%");
  word("clock", clock(now));
  $("prev").disabled = index <= 0;
  $("next").disabled = index+1 >= row.requests.length;
  word("event", req ? [
    tr("Request ","策略请求 ")+(index+1)+" / "+row.requests.length,
    tr("Tick ","步 ")+req[1], tr("Sent ","送达 ")+decimal(req[0]/1e6)+" s",
    req[2] != null ? tr("Exposure ","曝光 ")+decimal(req[2]/1e6)+" s" : ""
  ].filter(Boolean).join("  ·  ") : tr("No policy request","暂无策略请求"));
  for (const {video, key, offset, overlay} of panes) {
    const active = !key || !!(req && req[3].includes(key) && now >= offset);
    overlay.hidden = active;
    const t = Math.max(0, Math.min(duration-offset-.000001, now-offset));
    if (video.readyState >= 1 && (seek || Math.abs(video.currentTime-t)>.08)) video.currentTime = t;
    if (playing && now >= offset && now < duration && video.paused && !video.ended && video.readyState >= 1) {
      video.play().catch(e => { if (e.name !== "AbortError") showError(); });
    }
  }
}
function stop() {
  playing = false;
  cancelAnimationFrame(frame);
  panes.forEach(p => p.video.pause());
  $("play").replaceChildren(icon("play"));
}
function setTime(t) {
  stop();
  now = Math.min(duration,Math.max(0,t));
  sync(true);
}
function advance(timestamp) {
  if (!playing) return;
  now = Math.min(duration, Math.max(0,(timestamp-start)*Number($("speed").value)/1000));
  sync(false);
  if (now >= duration) stop(); else frame = requestAnimationFrame(advance);
}
function toggle() {
  if (playing) return stop();
  if (!panes.length || !duration) return;
  if (now >= duration-.00001) setTime(0);
  playing = true;
  start = performance.now()-now*1000/Number($("speed").value);
  $("play").replaceChildren(icon("pause"));
  sync(true);
  frame = requestAnimationFrame(advance);
}
function move(delta) {
  const q = row.requests[currentRequest()+delta];
  if (q) setTime(q[0]/1e6);
}
function expand(pane) {
  let n = 0;
  for (const view of panes) {
    const main = pane === view;
    view.el.classList.toggle("main", main);
    if (main) delete view.el.dataset.small; else view.el.dataset.small = ++n;
    view.el.setAttribute("aria-label",camera(view.key)+" · "+(main ? tr("Play or pause","播放或暂停") : tr("Enlarge","放大")));
  }
}
function showError() {
  $("error").hidden = false;
  word("error",tr("Cannot play this MP4. Keep the videos folder alongside report.html and try the file links below.",
                  "视频无法播放。请保留与报告同级的 videos 目录，也可用下方链接单独打开。"));
}
function videoPane(key, path, offset) {
  const video = node("video");
  video.preload = "auto";
  video.muted = true;
  video.playsInline = true;
  video.playbackRate = Number($("speed").value);
  const el = node("button",null,"pane");
  const overlay = node("span",tr("Unused for this request","本次未使用"),"unused");
  const tag = node("span",camera(key),"tag");
  if (!key) tag.append(node("b",tr("Recorded state","原状态")));
  const arrow = node("span",null,"enlarge");
  arrow.append(icon("swap"));
  el.append(video,overlay,tag,arrow);
  const pane = {el,video,key,offset,overlay};
  el.onclick = () => el.classList.contains("main") ? toggle() : expand(pane);
  video.onloadedmetadata = () => sync(true);
  video.onerror = showError;
  video.src = path;
  $("stage").append(el);
  panes.push(pane);
  const open = link(path,camera(key)+" ↗");
  const save = link(path,"");
  save.download = path.split("/").pop();
  save.setAttribute("aria-label",tr("Download ","下载 ")+camera(key));
  save.append(icon("down"));
  const pair = node("span",null,"mini");
  pair.append(open,save);
  $("links").append(pair);
}
function choose(v) {
  stop();
  panes.splice(0).forEach(({video}) => {
    video.onerror = null;
    video.onloadedmetadata = null;
    video.removeAttribute("src");
    video.load();
  });
  row = v;
  now = 0;
  duration = row.duration_s || 0;
  $("choose").value = row.episode_id;
  word("position", (episodes.indexOf(row)+1)+" / "+episodes.length);
  word("identity", [row.method, row.variant, robot(row)].filter(Boolean).join("  /  "));
  word("review-title", title(row.task));
  word("verdict",outcome(row));
  if (row.points) word("verdict",decimal(row.points.episode_score)+" / 100 · "+outcome(row));
  $("verdict").className = badge(row);
  const meta = [domain(row),row.seed != null ? tr("Seed ","种子 ")+row.seed : row.case_key,
                posture(row.posture), profile(row.budget), observation(row.observation)].filter(Boolean);
  $("meta").replaceChildren(...meta.map(v => node("span",v)));
  $("episode-skills").hidden = !row.dimensions;
  if (row.dimensions) $("skill-results").replaceChildren(skills(row));
  $("stage").replaceChildren();
  $("links").replaceChildren();
  $("error").hidden = true;
  if (row.global_video) videoPane("",row.global_video,0);
  for (const [key,view] of Object.entries(row.inputs)) videoPane(key,view.path,view.offset/1e6);
  if (row.terminal) $("links").append(link(row.terminal,tr("Terminal frame ↗","终态图 ↗")));
  $("stage").className = "stage "+(["","solo","one","two","three"][panes.length] || "three");
  $("player").hidden = $("strip").hidden = !panes.length;
  if (panes.length) expand(panes[0]);
  $("progress").max = duration;
  $("progress").disabled = $("play").disabled = !duration;
  word("length",clock(duration));
  sync(true);
  const facts = [outcome(row),ending(row), row.steps != null ? row.steps+tr(" steps"," 步") : "",
    row.feed_lift != null ? (row.feed_lift ? tr("Lifted","已提起") : tr("No lift","未提起")) : "",
    row.inserted_and_retained != null ? (row.inserted_and_retained ? tr("Retained","已插入并保持") : tr("Retention not achieved","未达到插入保持条件")) : "",
    row.failed_checks?.length ? tr("Failed checks ","未通过判据 ")+row.failed_checks.join(", ") : "",
    row.fault, row.duration_s === 0 ? tr("0 s · still frame only","仿真时长为 0 秒，仅展示静帧") : ""].filter(Boolean);
  word("outcome",facts.join(" · "));
  const origin = row.global_video ? tr("Global view from saved states, outside the policy. ","全景来自原始状态，仅供回放。") :
    tr("No verified global view. ","缺少可验证的全景。");
  const use = row.boundary === "declared_legacy" ? tr("Views declared on import.","导入时声明的相机。") :
    row.input_count == null ? tr("Unknown camera usage.","输入相机未确认。") :
    row.input_count ? tr("Views delivered to the policy adapter","送达策略接口的相机")+" · "+row.input_cameras.map(camera).join(", ") :
    tr("No camera delivered.","未发送相机图像。");
  word("source",origin+use+(row.missing_media.length ? " · "+row.missing_media.join(", ") : ""));
}

function detail(v) {
  word("detail-title", title(v.task));
  const entries = [
    [tr("Episode","回合"),v.episode_id], [tr("Protocol","协议"),v.protocol],
    [tr("Domain","领域"),domain(v)], [tr("Case","工位"),v.case_key], [tr("Robot","本体"),robot(v)],
    [tr("Seed","种子"),v.seed], [tr("Method","方法"),v.method],
    [tr("Budget","预算"),profile(v.budget)], [tr("Action","控制"),v.action],
    [tr("Control frequency","控制频率"),v.control_hz && v.control_hz+" Hz"],
    [tr("Strict verdict","严格判定"),outcome(v)], [tr("End","结束状态"),ending(v) || v.end_reason],
    [tr("Policy requests","策略请求"),v.queries],
    [tr("Time","仿真时长"),decimal(v.duration_s)+" s"],
    [tr("Wall time","运行用时"),decimal(v.wall_s)+" s"],
    [tr("Inference p95","推理 p95"),decimal(v.policy_ms_p95)+" ms"],
    [tr("Input views","输入相机"),v.input_cameras?.join(", ") || yes(v.input_count === 0 ? false : null)],
    [tr("Review renderer","回放渲染器"),v.renderer], [tr("Input profile","输入渲染"),v.visual_profile],
    [tr("Missing media","缺失项"),v.missing_media.join(", ")]
  ];
  const dl = node("dl",null,"map");
  for (const [k,value] of entries) if (value !== undefined && value !== null && value !== "") {
    dl.append(node("dt",k),node("dd",value));
  }
  const body = $("detail-content");
  body.replaceChildren(dl);
  if (v.points) {
    const p = v.points;
    body.prepend(node("p",tr("Episode score ","回合分 ")+decimal(p.episode_score)+" / 100    ·    "+
      tr("Skills ","能力 ")+decimal(p.skill_score)+"    ·    "+tr("Operations ","操作 ")+decimal(p.operation_score),"point-numbers"));
    if (p.score_reason) body.prepend(node("p",pointReason(p),"point-warning"));
    dl.append(node("dt",tr("Action evidence","动作依据")),node("dd",p.milestones.map(k=>criterionTitle(v.task,k)).join(" / ")));
    if (p.milestone_cap!=null) dl.append(node("dt",tr("Component cap","分项上限")),node("dd",decimal(p.milestone_cap)));
  }
  if (v.dimensions) body.prepend(skills(v));
  if (v.v2) {
    const gates = {quality:"Quality|操作质量", verification:"External verification|外部验收",
      validity:"Validity|仿真有效性"};
    dl.append(node("dt",tr("Native pass","原生通过")),node("dd",yes(v.native_strict)));
    for (const [key,title] of Object.entries(gates)) {
      dl.append(node("dt",label(title)),node("dd",stateName(v.v2.groups[key])));
    }
    body.append(node("h2",tr("Physical criteria","物理判据")));
    for (const spec of rules[v.task]) {
      const status = v.v2.checks[spec.key], item = node("details",null,"criterion");
      const head = node("summary");
      head.append(node("span",label(dimensions[spec.group] || gates[spec.group])+" · "+spec.key+" "),
        node("b",stateName(status),status === "PASS" ? "good" : status === "FAIL" ? "fail" : "hint"));
      item.append(head,node("p",spec.requirement+" · "+spec.unit+" · "+spec.window),
        node("code",spec.source));
      const c = v.points?.checks[spec.key];
      if (c) {
        if (c.points != null) head.append(node("strong",decimal(c.points)+tr(" pts"," 分"),"point-credit"));
        if (c.actual) item.append(node("pre",JSON.stringify(c.actual,null,2)));
        if (c.formula) item.append(node("p",tr("Partial credit · ","部分分 · ")+c.formula));
        if (c.reason) item.append(node("p",c.reason));
      }
      if (spec.requires.length) item.append(node("p",tr("Requires ","前置条件 ")+spec.requires.join(", ")));
      body.append(item);
    }
  }
  for (const [k,value] of [[tr("Native checks","原生判据"),v.native_checks || v.checks],[tr("Placement","布局"),v.placement]]) {
    if (value && Object.keys(value).length) body.append(node("h2",k),node("pre",JSON.stringify(value,null,2)));
  }
  const links = node("div",null,"downloads");
  if (v.score_status === "scored") {
    links.append(link(v.raw+"/result.json","result.json"),link(v.raw+"/report.json","report.json"));
    if (v.layout_sha256) links.append(link(v.raw+"/layout.json","layout.json"));
  }
  if (v.timeline) links.append(link(v.timeline,tr("Frame index","逐帧索引")));
  body.append(links);
  $("detail").showModal();
  body.scrollTop = 0;
}
function filter() {
  const q = $("search").value.trim().toLowerCase(), status = $("status").value;
  const batch = episodes.filter(v => (!$("task").value || $("task").value === v.task) &&
    (!$("variant").value || $("variant").value === v.variant) &&
    (!status || (status === "pass" && v.strict === true && v.split !== "fault") ||
     (status === "fail" && v.strict === false && v.split !== "fault") ||
     (status === "timeout" && v.end_reason === "timeout") ||
     (status === "fault" && v.split === "fault") || (status === "error" && v.strict === null) ||
     (status === "missing" && v.video_status !== "complete")) &&
    [v.episode_id,title(v.task),v.seed,robot(v),v.case_key,v.method].join(" ").toLowerCase().includes(q));
  batch.sort((a,b) => a.task.localeCompare(b.task) || a.seed-b.seed || a.variant.localeCompare(b.variant));
  $("rows").replaceChildren();
  for (const v of batch) {
    const trEl = node("tr");
    const name = node("td"), verdict = node("td"), actions = node("td");
    name.append(node("b",title(v.task)),node("span",v.episode_id.split("/")[1],"seed"));
    if (v.points) name.append(node("strong",tr("Episode ","回合分 ")+decimal(v.points.episode_score),"point-credit"));
    verdict.append(node("span",outcome(v),badge(v)));
    const video = node("td",mediaStatus(v));
    video.dataset.label = tr("Video  ","录像　");
    const speed = node("td",v.policy_ms_median == null ? "—" : decimal(v.policy_ms_median)+" ms");
    speed.dataset.label = tr("Median  ","推理　");
    const info = node("td",v.variant+" · "+robot(v));
    info.append(node("span",profile(v.budget),"seed"));
    const buttons = node("div",null,"act");
    if (v.global_video || Object.keys(v.inputs).length) {
      buttons.append(button(tr("Replay","回放"), () => {
        choose(v);
        location.hash = "review";
      }));
    }
    buttons.append(button(tr("Details","详情"),() => detail(v)));
    actions.append(buttons);
    trEl.append(name,info,verdict,video,speed,actions);
    $("rows").append(trEl);
  }
  $("none").hidden = !!batch.length;
  word("found",batch.length+" / "+episodes.length);
}
function scores() {
  word("episodes-title",tr(report.scored_rollouts+" of "+report.planned+" episodes scored",
      "已评分 "+report.scored_rollouts+" / "+report.planned+" 个回合"));
  const m = report.media;
  const facts = [report.unique_layouts+tr(" layouts"," 个布局"),
    tr("Verified global ","已验证全景 ")+m.accepted_global+"/"+m.expected_global,
    tr("Input videos ","输入视频 ")+m.included_inputs+"/"+m.expected_inputs,
    m.unknown_inputs ? tr("Unknown inputs ","输入未知 ")+m.unknown_inputs : ""].filter(Boolean).join("  ·  ");
  word("coverage",facts);
  word("scope",facts);
  skillScores();
  $("scores").replaceChildren();
  for (const [id,g] of Object.entries(report.by_variant)) {
    const box = node("div",null,"stat"), pair = node("div",null,"pair");
    const groups = report.milli?.groups.filter(item => item.variant === id) || [];
    const single = groups.length === 1 && groups[0].planned === g.planned ? groups[0] : null;
    const mixed = groups.length > 1 || (g.strict_rate == null && !g.missing);
    if (single) {
      const diagnostic = single.protocol.includes("diagnostic");
      const kind = diagnostic ? tr("Diagnostic only","仅作诊断") : tr("Strict success","严格成功");
      pair.append(node("strong",percent(single.overall.rate)),
        node("span",kind+tr(" · task average"," · 任务等权平均")));
    } else {
      pair.append(node("strong",mixed ? "—" : rate(g)),node("span",mixed ? tr("See protocol groups","分组查看") :
        g.passed+" / "+g.planned+tr(" passed"," 通过")));
    }
    box.append(node("h2",id),pair,node("small",[
      g.failed+tr(" failed"," 未通过"),g.missing+tr(" unscored"," 未评分"),g.timeouts+tr(" confirmed timeouts"," 已确认超时"),
      g.faults+tr(" faults"," 故障")
    ].join(" · ")));
    $("scores").append(box);
  }
  $("group-list").replaceChildren();
  for (const g of report.groups) {
    const p = node("p");
    const tags = [title(g.task),g.variant,robot(g),g.track,profile(g.budget),g.method,g.split,g.profile,g.observation];
    const score = g.split === "fault" ?
      tr("Invalid accepted ","缺陷件装入 ")+g.invalid_accepted+" / "+g.scored :
      (g.strict_rate == null ? tr("Scored ","已评分 ")+g.scored : g.passed)+" / "+g.planned+" · "+rate(g);
    p.append(node("span",tags.filter(Boolean).join(" · ")),node("b",score));
    $("group-list").append(p);
  }
}
function guide() {
  $("guide").replaceChildren();
  const cards = [
    [tr("Global view","固定全景"),
     tr("A separate renderer restores recorded physical states and checks all body poses. The policy has no access to this camera. The final state is a separate image.",
        "独立渲染器恢复评测时保存的物理状态并核对全部刚体位姿。全景不送入策略，终态另存为图片。")],
    [tr("Inputs","策略输入"),
     tr("Each MP4 follows requests at the policy API. Inactive cameras are hidden in this player. The original RGB pixels remain in observations.h5. Internal model masks are unknown.",
        "输入视频按照策略接口的请求取帧。未发送的相机在本页遮盖，无损像素保存在 observations.h5。模型内部掩码未知。")],
    [tr("Simulation time","仿真时间"),
     tr("Use the arrows to step through requests. A reused exposure can appear more than once. Videos stop at the episode boundary. The timeline holds exact timestamps for each source.",
        "左右方向键逐次查看请求。重复使用的原图可能出现多次，视频在回合边界结束。精确时间见逐帧索引。")],
    [tr("Scores and missing evidence","评分与缺项"),
     rules ? tr("Strict success requires all applicable capabilities and acceptance checks. Missing evidence, invalid physics and diagnostic runs cannot produce a complete MILLI score.",
       "严格成功要求所有适用能力和验收条件通过。缺少证据、物理无效或仅做诊断时，不发布完整 MILLI 分数。") :
     tr("Verdicts come from the native scorer. Missing media never changes a verdict. Diagnostic runs and privileged examples are separate from full-budget tests. Imported views may be declared rather than measured.",
        "原生评分器决定判定，缺失视频不改变分数。诊断、特权示例与完整预算评测分开统计。旧记录的视角可能由导入者声明。")]
  ];
  for (const [key,body] of cards) {
    const card = node("div",null,"notes");
    card.append(node("h2",key),node("p",body));
    $("guide").append(card);
  }
}
function route() {
  const home = $("card-tab").hidden ? "review" : "card";
  const id = ["review","episodes","files"].find(k => location.hash === "#"+k) || home;
  if (id !== "review") stop();
  for (const a of nav) {
    const section = a.hash.slice(1);
    $(section).hidden = section !== id;
    if (section === id) a.setAttribute("aria-current","page"); else a.removeAttribute("aria-current");
  }
  window.scrollTo(0,0);
}
function setup() {
  document.documentElement.lang = zh ? "zh-CN" : "en";
  word("lang",zh ? "EN" : "中文");
  for (const el of document.querySelectorAll("[data-t]")) el.textContent = label(el.dataset.t);
  if (rules) {
    word("verdict-note",tr("Strict success requires all applicable skills and gates. Open details for evidence.",
      "严格成功要求适用能力与验收条件全部通过。详情中可查测量来源、阈值和时段。"));
    word("scores-note",tr("Rates weight tasks equally. Unreached stages count as failures. The scorecard shows separate process points out of 100.",
      "各项通过率按适用任务等权平均，未到达计入端到端失败。百分制过程分的明细见成绩单。"));
  }
  for (const el of document.querySelectorAll("[data-label]")) {
    el.title = label(el.dataset.label);
    el.setAttribute("aria-label",el.title);
  }
  $("search").placeholder = $("search").title;
  word("count",report.planned);
  word("run",report.run_id.slice(0,10));
  $("choose").replaceChildren(...episodes.map(v => new Option(v.episode_id+" · "+outcome(v),v.episode_id)));
  for (const key of ["task","variant"]) {
    const opts = [...new Set(episodes.map(v => v[key]))].map(id => new Option(key === "task" ? title(id): id,id));
    const all = key === "task" ? tr("All tasks","全部任务") : tr("All variants","全部版本");
    $(key).replaceChildren(new Option(all,""),...opts);
  }
  $("status").replaceChildren(...[
    ["",tr("All outcomes","全部判定")],["pass",tr("Passed","通过")],["fail",tr("Failed","未通过")],
    ["timeout",tr("Timeout","超时")],["fault",tr("Fault split","缺陷组")],
    ["error",tr("Unscored","未评分")],["missing",tr("Missing video","视频不全")]
  ].map(([k,t]) => new Option(t,k)));
  choose(row || episodes.find(v => v.global_video) || episodes[0]);
  scores();
  initScorecard();
  guide();
  filter();
  route();
}
$("lang").onclick = () => { zh = !zh; setup(); };
$("choose").onchange = () => choose(episodes[$("choose").selectedIndex]);
$("checks").onclick = () => { stop(); detail(row); };
$("close").onclick = () => $("detail").close();
$("play").onclick = toggle;
$("progress").oninput = () => setTime(Number($("progress").value));
$("speed").onchange = () => {
  if (playing) start = performance.now()-now*1000/Number($("speed").value);
  panes.forEach(p => p.video.playbackRate = Number($("speed").value));
};
$("prev").onclick = () => move(-1);
$("next").onclick = () => move(1);
$("fullscreen").hidden = !document.fullscreenEnabled;
$("fullscreen").onclick = () => document.fullscreenElement ? document.exitFullscreen() : $("player").requestFullscreen();
for (const key of ["task","variant","status","search"]) $(key).oninput = filter;
$("reset").onclick = () => {
  for (const k of ["task","variant","status","search"]) $(k).value = "";
  filter();
};
document.addEventListener("keydown", e => {
  if ($("detail").open || $("review").hidden || /^(INPUT|SELECT|BUTTON|A)$/.test(e.target.tagName) ||
      e.ctrlKey || e.altKey || e.metaKey) return;
  if ([" ","ArrowLeft","ArrowRight"].includes(e.key)) {
    e.preventDefault();
    if (e.key === " ") toggle(); else move(e.key === "ArrowRight" ? 1 : -1);
  }
});
document.addEventListener("visibilitychange", () => { if (document.hidden) stop(); });
window.addEventListener("hashchange",route);
setup();
