"use strict";
const $ = id => document.getElementById(id);
const {summary: report, episodes, titles, rules} = JSON.parse($("data").textContent);
const nav = [...document.querySelectorAll("nav a")];
const panes = [];
let row, now = 0, duration = 0, playing = false, frame = 0, start = 0;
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
  const localName = strings.tasks[task]?.[locales.indexOf(language)];
  if (localName) return localName;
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
const profile = id => ({"diagnostic":tr("Short budget","短预算"), example:tr("Example","示例"),
  "full-budget":tr("Full budget","完整预算")})[id] || id || "—";
const stateName = s => ({
  PASS:tr("Passed","通过"), FAIL:tr("Failed","未通过"), NOT_REACHED:tr("Not reached","未到达"),
  UNKNOWN:tr("Unknown","缺证据"), INVALID:tr("Invalid","无效"), "N/A":tr("N/A","不适用")
})[s] || s;
// Legacy reports have a single verdict and no functional assessment.
const verdict = v => v.v2 ? v.functional : v.strict;
const successRate = g => "functional_rate" in g ? g.functional_rate : g.strict_rate;
function outcome(v) {
  if (v.score_status !== "scored") {
    return ({pending:tr("Pending","未执行"), error:tr("Run error","运行异常"),
      invalid:tr("Invalid evidence","记录异常"), interrupted:tr("Interrupted","中断")})[v.score_status] || "—";
  }
  const passed = verdict(v);
  if (passed == null) return stateName(v.v2?.functional ?? "UNKNOWN");
  if (v.split === "fault") return passed ? tr("Invalid accepted","缺陷件装入") : tr("Invalid rejected","缺陷件未装入");
  return passed ? tr("Passed","通过") : tr("Failed","未通过");
}
const badge = v => verdict(v) == null || v.split === "fault" ? "pill" : verdict(v) ? "good" : "fail";
const yes = value => value == null ? "—" : value ? tr("Yes","是") : tr("No","否");
const decimal = value => formatted(value,2);
const mediaStatus = v => ({complete:tr("Complete","齐全"),partial:tr("Partial","部分"),
  missing:tr("Missing","缺失")})[v.video_status];
const posture = key => ({home:tr("Home","待机起步"), ready:tr("Pre-grasp","预抓取起步"),
  handoff:tr("Handoff","交接起步")})[key] || key;
const observation = key => ({rgb_proprio:tr("RGB + proprioception","图像与本体感知"),rgb:tr("RGB","仅图像"),
  proprio:tr("Proprioception","仅本体感知"),state:tr("Privileged state","特权状态")})[key] || key;
const ending = v => ({truncated:tr("Budget reached","达到预算"), terminated:tr("Terminated","任务结束"),timeout:tr("Timeout","超时"),
  interrupted:"",unknown:"",rollout_error:"",invalid_record:""})[v.end_reason];
const robot = v => [v.robot === "ac" ? "AC-One" : v.robot,
  ({left:tr("Left","左臂"),right:tr("Right","右臂")})[v.arm] || v.arm].filter(Boolean).join(" ");
const pad = n => String(n).padStart(2,"0");
const clock = t => pad(Math.floor(t/60)) + ":" + pad(Math.floor(t)%60) + "." + pad(Math.floor(t*100+1e-6)%100);
const percent = value => value == null ? "—" : formatted(value*100,1)+"%";
const rate = g => percent(successRate(g));
const dimensions = {mounting:"Mounting|安装", insertion:"Insertion|插接", locking:"Locking|锁紧",
  loosening:"Loosening|松脱", inspection:"Inspection|检验"};
const publicGroups = {...dimensions, quality:"Quality|结果条件", verification:"External verification|外部验收",
  safety:"Safety|安全合规"};
function taskCriteria(task) {
  return rules[task].filter(spec => Object.hasOwn(publicGroups, spec.group));
}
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
    cols[2] = "Functional SR|功能成功率";
    cols.push("MILLI / 100|MILLI 综合分","Safety compliance|安全合规率");
  }
  $("milli-cols").replaceChildren(...cols.map(name => node("th",label(name))));
  const tasks = n => n+tr(n === 1 ? " task" : " tasks"," 项任务");
  $("milli-rows").replaceChildren();
  for (const [gi,g] of groups.entries()) {
    const graded = report.scorecard?.groups[gi];
    const line = node("tr"), group = node("th",[g.variant,robot(g)].filter(Boolean).join(" · "));
    group.scope = "row";
    const protocol = g.protocol?.replace("diagnostic",profile("diagnostic"));
    group.append(node("small", [g.method,protocol,graded?.stride && tr("Stride ","采样间隔 ")+graded.stride].filter(Boolean).join(" · ")));
    if (g.unresolved_protocol)
      group.append(node("small",tr("Unknown protocol for missing runs","缺失回合协议不明"),"missing"));
    const coverage = node("td",g.scored+" / "+g.planned);
    coverage.append(node("small",tasks(g.task_count)));
    line.append(group,coverage);
    function metricCell(metric, score) {
      const cell = node("td");
      if (!metric?.eligible) cell.append(node("span",na(),"hint"));
      else {
        cell.append(node("b",score === undefined ? percent(metric.rate) : decimal(score)),
          node("small",tasks(metric.eligible)));
        if (metric.not_reached) cell.append(node("small",metric.not_reached+tr(" not reached"," 未到达")));
        if (metric.invalid) cell.append(node("small",metric.invalid+tr(" invalid"," 无效")));
        const missing = metric.unknown ?? metric.missing;
        if (missing) cell.append(node("small",missing+tr(" unknown"," 回合缺证据"),"missing"));
        if (metric.not_reached && metric.reached) cell.append(node("small",
          tr("Once reached ","到达后 ")+percent(metric.reached_rate)));
      }
      return cell;
    }
    line.append(metricCell(rules ? g.functional : g.overall));
    for (const axis of Object.keys(dimensions)) {
      line.append(metricCell(g.dimensions[axis], graded?.dimension_scores[axis]));
    }
    if (rules) {
      const cell = node("td");
      cell.append(node("b",decimal(graded?.milli_score)));
      line.append(cell,metricCell(g.gates.safety));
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
  word("error",tr("Video unavailable. Check the videos folder.","无法播放，请检查 videos 目录。"));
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
  const facts = [ending(row), row.steps != null ? row.steps+tr(" steps"," 步") : "",
    row.failed_checks?.length ? tr("Failed","未通过")+" · "+row.failed_checks.map(k=>criterionTitle(row.task,k)).join(", ") : "",
    row.v2 ? tr("Safety","安全合规")+" · "+stateName(row.v2.groups.safety) : row.fault].filter(Boolean);
  word("outcome",facts.join(" · ") || outcome(row));
  const views = [row.global_video && camera(""), ...(row.input_cameras || []).map(camera)].filter(Boolean);
  word("source",views.join(" · ") || "—");
}

function detail(v) {
  word("detail-title", title(v.task));
  const entries = [
    [tr("Episode","回合"),v.episode_id], [tr("Protocol","协议"),v.protocol],
    [tr("Domain","领域"),domain(v)], [tr("Case","工位"),v.case_key], [tr("Robot","本体"),robot(v)],
    [tr("Seed","种子"),v.seed], [tr("Method","方法"),v.method],
    [tr("Budget","预算"),profile(v.budget)], [tr("Action","控制"),v.action],
    [tr("Control frequency","控制频率"),v.control_hz && v.control_hz+" Hz"],
    [v.v2 ? tr("Functional completion","功能完成") : tr("Verdict","判定"),outcome(v)],
    [tr("End","结束状态"),ending(v) || v.end_reason],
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
    body.prepend(node("p",tr("Episode score ","回合分 ")+decimal(p.episode_score)+" / 100","point-numbers"));
    if (p.score_reason) body.prepend(node("p",pointReason(p),"point-warning"));
  }
  if (v.dimensions) body.prepend(skills(v));
  if (v.v2) {
    for (const key of ["quality","verification","safety"]) {
      const title = publicGroups[key];
      dl.append(node("dt",label(title)),node("dd",stateName(v.v2.groups[key])));
    }
    body.append(node("h2",tr("Physical criteria","物理判据")));
    for (const spec of taskCriteria(v.task)) {
      const status = v.v2.checks[spec.key], item = node("details",null,"criterion");
      const head = node("summary");
      head.append(node("span",label(publicGroups[spec.group])+" · "+spec.key+" "),
        node("b",stateName(status),status === "PASS" ? "good" : status === "FAIL" ? "fail" : "hint"));
      const prefix=status==="FAIL" ? tr("Requirement not met","未满足要求")+" · " : "";
      item.append(head,node("p",prefix+physicalRule(spec)));
      const c = v.points?.checks[spec.key];
      if (c) {
        if (c.points != null) head.append(node("strong",decimal(c.points)+tr(" pts"," 分"),"point-credit"));
        if (c.actual) item.append(node("pre",JSON.stringify(c.actual,null,2)));
        if (c.score_axis) item.append(node("p",tr("Scored under ","计入 ")+label(dimensions[c.score_axis])));
        if (c.credit_basis==="no_result") item.append(node("p",tr("No supporting result","没有相应的任务进展证据")));
        if (c.formula) item.append(node("p",formulaText(c.formula)));
        const reason=checkReason(c,status,v);
        if (reason) item.append(node("p",reason));
      }
      if (spec.requires.length && !c?.blocked_by.length) item.append(node("p",tr("Requires ","前置条件 ")+spec.requires.join(", ")));
      body.append(item);
    }
  }
  if (!v.v2 && v.checks && Object.keys(v.checks).length)
    body.append(node("h2",tr("Checks","判据")),node("pre",JSON.stringify(v.checks,null,2)));
  if (v.placement && Object.keys(v.placement).length)
    body.append(node("h2",tr("Placement","布局")),node("pre",JSON.stringify(v.placement,null,2)));
  const links = node("div",null,"downloads");
  if (v.score_status === "scored") {
    if (!v.v2) links.append(link(v.raw+"/result.json","result.json"),link(v.raw+"/report.json","report.json"));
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
    (!status || (status === "pass" && verdict(v) === true && v.split !== "fault") ||
     (status === "fail" && verdict(v) === false && v.split !== "fault") ||
     (status === "timeout" && v.end_reason === "timeout") ||
     (status === "fault" && v.split === "fault") || (status === "error" && verdict(v) == null) ||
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
  word("episodes-title",tr("Episodes","回合")+" · "+report.scored_rollouts+" / "+report.planned);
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
    const mixed = groups.length > 1 || (successRate(g) == null && !g.missing);
    if (single) {
      const kind = rules ? tr("Functional SR","功能成功率") : tr("Overall","综合");
      const metric = rules ? single.functional : single.overall;
      pair.append(node("strong",percent(metric.rate)),
        node("span",kind+tr(" · task average"," · 任务等权平均")));
    } else {
      pair.append(node("strong",mixed ? "—" : rate(g)),node("span",mixed ? tr("See protocol groups","分组查看") :
        g.passed+" / "+g.planned+tr(" passed"," 通过")));
    }
    box.append(node("h2",id),pair,node("small",[
      g.failed+tr(" failed"," 未通过"),g.missing+tr(" unscored"," 未评分"),g.timeouts+tr(" confirmed timeouts"," 已确认超时"),
      !rules && g.faults+tr(" faults"," 故障")
    ].filter(Boolean).join(" · ")));
    $("scores").append(box);
  }
  $("group-list").replaceChildren();
  for (const g of report.groups) {
    const p = node("p");
    const tags = [title(g.task),g.variant,robot(g),g.track,profile(g.budget),g.method,g.split,g.profile,g.observation];
    const score = g.split === "fault" ?
      tr("Invalid accepted ","缺陷件装入 ")+g.invalid_accepted+" / "+g.scored :
      (successRate(g) == null ? tr("Scored ","已评分 ")+g.scored : g.passed)+" / "+g.planned+" · "+rate(g);
    p.append(node("span",tags.filter(Boolean).join(" · ")),node("b",score));
    $("group-list").append(p);
  }
}
function guide() {
  $("guide").replaceChildren();
  const cards = [
    [tr("Global view","固定全景"),"videos/global/"],
    [tr("Input views","输入相机"),"videos/inputs/"],
    [tr("Physical criteria","物理判据"),document.querySelector(".card-tools a")?.getAttribute("href") || "records/manifest.json"],
    [tr("Frame index","逐帧索引"),"records/traces/"]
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
  if (id === "card") fitSeeds();
  window.scrollTo(0,0);
}
function setup() {
  document.documentElement.lang = language;
  document.title = "MILLI · "+tr("Evaluation","评测");
  $("lang").value = language;
  for (const el of document.querySelectorAll("[data-t]")) el.textContent = label(el.dataset.t);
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
  word("verdict-label",rules ? tr("Functional completion","功能完成") : tr("Verdict","判定"));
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
$("lang").onchange = () => {
  const state = ["task","variant","status"].map(id=>[id,$(id).value]);
  const time = now, view = panes.find(p=>p.el.classList.contains("main"))?.key;
  const running = playing, y = window.scrollY;
  language = $("lang").value;
  setup();
  for (const [id,value] of state) $(id).value = value;
  filter();
  const main = panes.find(p=>p.key===view);
  if (main) expand(main);
  if (!$("review").hidden) {
    setTime(time);
    if (running) toggle();
  }
  window.scrollTo(0,y);
};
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
