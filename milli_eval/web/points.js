// Offline scorecard. All numbers come from the same checked Python projection.
"use strict";
let scopeKey = null, taskKey, focusID;
function pointReason(p) {
  return ({
    excluded: tr("Excluded from scoring.","示例或缺陷件不参加评分。"),
    insufficient_evidence: tr("Insufficient evidence for a score.","证据不足或回合无效，不给分。"),
    motion_stop: tr("Motion safety stop. Episode score is zero.","触发运动安全停机，回合分为零。"),
    no_milestone: tr("No task action established. Zero points. ","未观察到有效任务动作，回合分为零。"),
    partial_milestone: tr("Partial task action caps each component. ","动作证据不完整，分项受起步进度限制。")
  })[p.score_reason] + (["no_milestone","partial_milestone"].includes(p.score_reason) ?
     " · "+p.milestones.join(" / ")+" ≤ "+decimal(p.milestone_cap) : "");
}
function criterionTitle(task, k) {
  const names = {
    feed_lift:"Pick up cable|取料抬升", audit_depth:"Reach inspection depth|进入验收深度",
    depth:"Insertion depth|末段插深", latch:"Latch recovery|锁舌回弹", pins:"Pin contact|触点导通",
    pull:"Pull test|回拉验证", control:"Grip during insertion|推进夹持", released:"Release|松开插头",
    free:"Clearance|无干涉", quality:"Penetration limits|穿透量", solver:"Solver|求解器",
    pull_solver:"Pull solver|回拉求解器", motion_safe:"Motion safety|运动安全",runtime_valid:"Simulation|仿真有效"
  };
  return task === "rj45" && names[k] ? label(names[k]) : k;
}
function addText(parent, tag, text, cls) {
  const el = node(tag,text,cls);
  parent.append(el);
  return el;
}
function scoreBox(parent, cls) {
  return addText(parent,"div",null,cls);
}
function pointBar(value) {
  const rail = node("div",null,"point-rail");
  if (value != null) addText(rail,"i").style.width = value+"%";
  return rail;
}
function initScorecard() {
  const card = report.scorecard;
  $("card-tab").hidden = !card?.groups.length;
  if ($("card-tab").hidden) return;
  document.querySelector(".brand").href = "#card";
  const sel = $("point-scope");
  const options = card.groups.map((g,i) => new Option([
    card.groups.length>1 ? tr("Group ","分组 ")+(i+1) : null,
    g.stride ? tr("Stride ","图像间隔 ")+g.stride : g.method,
    g.planned+tr(" episodes"," 回合")].filter(Boolean).join("  ·  "),String(i)));
  if (card.mixed_preview) options.unshift(new Option(tr("All ","全部 ")+card.mixed_preview.planned+
    tr(" episodes · Mixed preview"," 回合 · 混合预览"),"mix"));
  sel.replaceChildren(...options);
  sel.value = scopeKey ?? options[0].value;
  sel.onchange = () => { taskKey = focusID = null; drawScorecard(); };
  const explain = $("point-explain");
  explain.replaceChildren();
  for (const text of [
    tr("Episode · 80% skills + 20% operations. Average checks within each skill, then average applicable skills. Operations include task quality and external verification. Skills receive 100% weight without operation checks.",
       "回合分 = 适用能力均分 × 80% + 操作分 × 20%。各能力内部的判据等权，操作分包含任务质量及外部验收。无操作项时，能力占 100%。"),
    tr("Passed checks earn 100. Unreached and failed event checks earn zero. Where measured progress is reliable, a failed check earns up to 95. A valid simulation is required. Motion stops score zero. Task action evidence caps each component.",
       "通过记 100，未到达和失败的布尔事件记 0。有可靠数值时，失败判据最多得 95 分。仿真无效不评分，运动安全停机记 0。各分项受有效动作进度限制，详情列出依据。"),
    tr("Task · Mean episode score under one protocol. MILLI · Combine each skill with operations, average applicable tasks within that skill, then weight covered skills equally. Missing evidence withholds the affected score.",
       "任务分取同配置的回合均分。MILLI 综合分先将各维能力与操作分按上述权重组合，再按适用任务等权平均，最后对适用维度等权平均。缺少必要证据时，相应成绩留空。"),
    tr("Strict SR · Original v2 verdict, averaged equally over tasks. Partial credit never counts as a strict pass. Compare only runs with matching settings and coverage.",
       "严格成功率沿用 v2 的整回合判定，按任务等权平均。部分分不会计为成功。请在相同设置、相同覆盖范围下比较。")
  ]) addText(explain,"p",text);
  drawScorecard();
}
function drawScorecard() {
  const card = report.scorecard;
  scopeKey = $("point-scope").value;
  const mixed = scopeKey === "mix";
  const g = mixed ? card.mixed_preview : card.groups[Number(scopeKey)];
  const batch = episodes.filter(e => e.points?.group_index != null && (mixed || e.points.group_index === Number(scopeKey)));
  const first = batch[0], tasks = Object.keys(g.by_task);
  if (!tasks.includes(taskKey)) taskKey = tasks[0];
  word("card-run",[first.checkpoint || first.method,first.variant === "default" ? "" : first.variant,
    first.robot==="ac" ? "AC-One" : first.robot, first.control_hz && first.control_hz+" Hz"].filter(Boolean).join("  /  "));
  word("card-title",tasks.length===1 ? title(taskKey) : tr("MILLI scorecard","MILLI 评测成绩单"));
  const note = $("point-note");
  note.replaceChildren();
  if (mixed) {
    addText(note,"span",tr("Diagnostic","诊断预览"),"point-tag");
    addText(note,"span",tr("Image strides differ. Select a group above to see comparable scores.",
      "图像采样间隔不同，合并结果仅供诊断。可在上方切换分组。"));
    for (const [i,x] of card.groups.entries()) {
      const btn = button(tr("Stride ","间隔 ")+(x.stride ?? "—")+"  ·  "+x.planned+tr(" eps"," 回合")+"  ·  "+decimal(x.milli_score),
        () => { $("point-scope").value=String(i); $("point-scope").onchange(); });
      note.append(btn);
    }
  } else {
    addText(note,"span",g.protocol+(g.stride ? tr(" · Image stride "," · 图像采样间隔 ")+g.stride : "")+
      (card.groups.length>1 ? " · "+(g.method || "—")+" · "+g.config_sha256.slice(0,8) : ""));
  }
  if (!g.complete || !g.full_budget) addText(note,"span",!g.complete ?
    tr("Incomplete evidence","证据不完整") : tr("Diagnostic budget","短测分数仅供诊断"),"point-tag");
  const zone = $("point-summary");
  zone.replaceChildren();
  const hero = scoreBox(zone,"point-hero");
  const headline = scoreBox(hero,"point-between");
  addText(headline,"b",tr("MILLI score","MILLI 综合分"));
  addText(headline,"span",g.coverage+" / 5 "+tr("skills","维适用"),"point-cover");
  const metric = scoreBox(hero,"point-metric");
  addText(metric,"strong",decimal(g.milli_score));
  addText(metric,"span"," / 100");
  const foot = scoreBox(hero,"point-between point-foot");
  addText(foot,"span",tr("Strict SR","严格成功率"));
  addText(foot,"b",percent(g.strict_rate));
  addText(foot,"span",g.passed+" / "+g.planned+tr(" passed"," 回合成功"));
  const panel = scoreBox(zone,"point-panel point-skills");
  const h = scoreBox(panel,"point-between");
  addText(h,"h2",tr("Capability scores","五维能力分"));
  addText(h,"span",tr("Before operation weighting","计入操作权重前"),"point-muted");
  Object.entries(dimensions).forEach(([k,name],i) => {
    const val = g.dimension_scores[k], line=scoreBox(panel,"point-skill");
    const applies = batch.some(e => e.v2.groups[k]!=="N/A");
    addText(line,"em","MILLI"[i]);
    addText(line,"span",label(name));
    line.append(pointBar(val));
    addText(line,"b",applies ? decimal(val) : na(),applies ? "" : "point-muted");
    if (!applies) line.classList.add("point-na");
  });
  const picker = $("point-tasks");
  picker.replaceChildren();
  const top = scoreBox(picker,"point-between point-task-title");
  addText(top,"h2",tr("Task scores","任务成绩"));
  if (tasks.length>1) {
    const taskSelect = node("select");
    taskSelect.setAttribute("aria-label",tr("Choose task","选择任务"));
    for (const k of tasks) taskSelect.add(new Option(title(k)+"  ·  "+decimal(g.by_task[k].task_score),k));
    taskSelect.value = taskKey;
    taskSelect.onchange = () => { taskKey=taskSelect.value; focusID=null; drawScorecard(); };
    top.append(taskSelect);
  }
  addText(top,"span",g.graded+" / "+g.planned+tr(" scored"," 回合已评分"),"point-muted");
  const t = g.by_task[taskKey], taskRows = batch.filter(e=>e.task===taskKey);
  const strip = scoreBox(picker,"point-panel point-task");
  for (const [k,v] of [[tr("Task","当前任务"),title(taskKey)],[tr("Task score","任务均分"),decimal(t.task_score)],
    [tr("Operations","操作均分"),decimal(t.operation_score)], [tr("Strict SR","严格成功率"),percent(t.strict_rate)],
    [tr("Scored","已评分"),t.graded+" / "+t.planned]]) {
    const field = scoreBox(strip,"point-field");
    addText(field,"span",k);addText(field,"b",v);
  }
  drawEpisodes(taskRows);
  drawCriteria(taskRows);
}
function drawEpisodes(list) {
  const host = $("point-charts");
  host.replaceChildren();
  const chart=scoreBox(host,"point-panel point-chart");
  const side=scoreBox(host,"point-panel point-side");
  const above=scoreBox(chart,"point-between");
  addText(above,"h2",tr("Episode scores","回合得分"));
  addText(above,"span",tr("Select a bar for details","点选柱条查看回合"),"point-muted");
  const graph=scoreBox(chart,"point-graph");
  const scale=scoreBox(graph,"point-scale");
  for (const t of [100,75,50,25,0]) addText(scale,"span",t);
  const scroll=scoreBox(graph,"point-scroll");
  const bars=scoreBox(scroll,"point-bars");
  bars.style.minWidth=(list.length*29)+"px";
  const top=list.reduce((a,b)=>(a.points.episode_score??-1)>=(b.points.episode_score??-1)?a:b);
  const focus = list.find(v=>v.episode_id===focusID) || top;
  function select(e) {
    focusID=e.episode_id;
    for (const b of bars.children) b.setAttribute("aria-pressed",String(b.dataset.id===focusID));
    side.replaceChildren();
    const header = scoreBox(side,"point-between");
    addText(header,"h2",e.seed==null?e.case_key:tr("Seed ","种子 ")+e.seed);
    addText(header,"span",outcome(e),badge(e));
    const line=scoreBox(side,"point-side-n");
    addText(line,"strong",decimal(e.points.episode_score));
    addText(line,"span",tr(" / 100 pts"," / 100 分"));
    if (e===top && e.points.episode_score!=null) addText(line,"b",tr("Best","本任务最高"),"point-tag");
    addText(side,"p",e.points.episode_score == null ? tr("No score","暂无分数") :
      tr("Skills ","能力 ")+decimal(e.points.skill_score)+"  ×  "+(e.points.operation_score==null?"100%":
      "80%  +  "+tr("Operations ","操作 ")+decimal(e.points.operation_score)+"  ×  20%"),"point-breakdown");
    const failures=e.v2.failed.map(k=>criterionTitle(e.task,k));
    const reason = e.points.score_reason ? pointReason(e.points) : failures.length ?
      tr("Failed · ","未通过 · ")+failures.join(tr(", ","、")) :
      e.strict ? tr("All criteria met","满足全部判据") : e.points.outcome_reason;
    addText(side,"p",reason,"point-cause");
    const actions=scoreBox(side,"point-links");
    if (e.global_video || Object.keys(e.inputs).length)
      actions.append(button(tr("▶  Replay","▶  同步回放"),()=>{choose(e);location.hash="review";}));
    actions.append(button(tr("Check details →","判据详情 →"),()=> detail(e)));
  }
  for (const [i,e] of list.entries()) {
    const n=e.points.episode_score, name=e.seed??(i+1);
    const b=button("",()=>select(e));
    b.className="point-bar";
    b.dataset.id=e.episode_id;
    b.title=e.episode_id+" · "+decimal(n);
    b.setAttribute("aria-label",b.title);
    const fill=addText(b,"i");
    fill.style.height=(n??0)+"%";
    if (n===null) b.classList.add("no-grade");
    addText(b,"span",name);
    addText(b,"b",decimal(n));
    bars.append(b);
  }
  select(focus);
  scroll.scrollLeft=Math.max(0,list.indexOf(focus)*29-scroll.clientWidth/2);
  const below=scoreBox(chart,"point-between point-caption");
  addText(below,"span",tr("Seed / episode","种子 / 回合编号")+
    (scroll.scrollWidth>scroll.clientWidth ? tr(" · Scroll ↔"," · 左右滑动 ↔") : ""));
  addText(below,"span",tr("Best score  ","最高分  ")+decimal(top.points.episode_score));
}
function drawCriteria(list) {
  const zone=$("point-evidence");
  zone.replaceChildren();
  const h=scoreBox(zone,"point-between");
  addText(h,"h2",tr("Check breakdown","判据统计"));
  addText(h,"span",tr("Select a check to see the threshold","展开判据看阈值与测量窗口"),"point-muted");
  const grid=scoreBox(zone,"point-panel point-checks");
  const columns=scoreBox(grid,"point-check-row point-labels");
  const states=["PASS","FAIL","NOT_REACHED","UNKNOWN"];
  for (const t of [tr("Check","判据"),tr("Breakdown","判定分布"),tr("Pass","通过"),tr("Fail","失败"),
     tr("Unreached","未到达"),tr("Other","其他")]) addText(columns,"span",t);
  const task=list[0].task;
  const specs=[...rules[task]];
  if (task==="rj45") {
    const order=["feed_lift","audit_depth","depth","pins","latch","released","pull","control","quality","free","motion_safe","runtime_valid","solver","pull_solver"];
    specs.sort((a,b)=>order.indexOf(a.key)-order.indexOf(b.key));
  }
  for (const r of specs) {
    const counts=[0,0,0,0];
    for (const e of list) {
      const idx=states.indexOf(e.v2.checks[r.key]);
      counts[idx<0?3:idx]++;
    }
    const det=addText(grid,"details"), row=addText(det,"summary",null,"point-check-row");
    addText(row,"b",criterionTitle(task,r.key));
    const dist=scoreBox(row,"point-dist");
    for (const [i,n] of counts.entries()) {
      const seg=addText(dist,"i",null,"seg"+i);
      seg.style.width=(n/list.length*100)+"%";
      addText(row,"span",n,"seg-n"+i);
    }
    const category = dimensions[r.group] ? label(dimensions[r.group]) : label({
      quality:"Quality|操作质量",validity:"Validity|有效性",verification:"Verification|外部验收"}[r.group]);
    addText(det,"p",[r.key,category,r.requirement,r.unit,r.window].join("  ·  "));
  }
}
