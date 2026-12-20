// Offline scorecard. All numbers come from the same checked Python projection.
"use strict";
let scopeKey = null, taskKey, focusID;
function pointReason(p) {
  return ({
    excluded:tr("Excluded","不计分"),
    insufficient_evidence:tr("Insufficient evidence","证据不足"),
    motion_stop:tr("Stage not reached","未进入该阶段")
  })[p.score_reason] || "—";
}
function criterionTitle(task, k) {
  const names = {
    feed_lift:"Pick up cable|取料抬升", audit_depth:"Reach inspection depth|进入验收深度",
    depth:"Insertion depth|末段插深", latch:"Latch recovery|锁舌回弹", pins:"Pin contact|触点导通",
    pull:"Pull test|回拉验证", released:"Release|松开插头", free:"Clearance|无干涉",
    motion_safe:"Motion safety|运动安全"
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
function episodeCount(n) {
  return n+tr(n===1 ? " episode" : " episodes"," 回合");
}
// Keep every episode selectable, even when only some seed labels fit.
function fitSeeds() {
  const bars = document.querySelector(".point-bars");
  if (!bars?.clientWidth) return;
  const buttons = Array.from(bars.children);
  const width = bars.clientWidth / buttons.length;
  const tags = buttons.map(b=>b.querySelector("span"));
  const digits = tags.reduce((n,tag)=>Math.max(n,tag.textContent.length),0);
  const slot = Math.max(32, digits*7+10);
  const gap = Math.ceil(slot/width);
  const selected = buttons.findIndex(b=>b.getAttribute("aria-pressed")==="true");
  // Keep the selected seed visible at both ends, even for long numeric IDs.
  const center = (selected+.5)*width;
  const offset = Math.max(slot/2-center, Math.min(0,bars.clientWidth-slot/2-center));
  for (const [i,tag] of tags.entries()) {
    const x = (i+.5)*width;
    tag.hidden = i!==selected && ((i-selected)%gap!==0 || x<slot/2 ||
      x>bars.clientWidth-slot/2 || Math.abs(x-center-offset)<slot);
    tag.style.transform = i===selected ? "translateX("+offset+"px)" : "";
  }
  const scroll=bars.parentElement;
  if (scroll.scrollWidth>scroll.clientWidth) {
    scroll.scrollLeft=Math.max(0,(selected+.5)*width-scroll.clientWidth/2);
  }
}
window.addEventListener("resize",fitSeeds);
function initScorecard() {
  const card = report.scorecard;
  $("card-tab").hidden = !card?.groups.length;
  if ($("card-tab").hidden) return;
  document.querySelector(".brand").href = "#card";
  const sel = $("point-scope");
  const options = card.groups.map((g,i) => new Option([
    card.groups.length>1 && !card.mixed_preview ? "#"+(i+1)+" "+(g.variant||g.robot) : null,
    g.stride ? tr("Stride ","图像间隔 ")+g.stride : g.method,
    episodeCount(g.planned),
    card.groups.length>1 ? decimal(g.milli_score) : null
  ].filter(Boolean).join(" · "),String(i)));
  if (card.mixed_preview) options.unshift(new Option(episodeCount(card.mixed_preview.planned)+
    " · "+tr("Mixed preview","混合预览"),"mix"));
  sel.replaceChildren(...options);
  sel.value = scopeKey ?? options[0].value;
  sel.onchange = () => { taskKey = focusID = null; drawScorecard(); };
  const explain = $("point-explain");
  explain.replaceChildren();
  for (const [k,v] of [
    [tr("Episode score","回合分"),tr("Mean of applicable skills. Safety is reported separately.","适用能力等权。安全合规单独报告。")],
    [tr("Task score","任务分"),tr("Mean episode score for one task.","同一任务的回合均分。")],
    [tr("MILLI score","综合分"),tr("Average applicable tasks per skill, then average skills.","各维度内适用任务等权，再对维度等权。")],
    [tr("Functional SR","功能成功率"),tr("All required outcomes must pass. Partial credit alone does not count as success.","所有必要结果均满足才算成功，部分得分不计为成功。")],
    [tr("Safety compliance","安全合规率"),tr("Safety checks do not affect functional success or skill scores.","安全合规单独统计，不影响功能成功率和五维得分。")],
    [tr("Partial credit","部分分"),tr("Measured shortfalls earn up to 95. Unreached checks score zero.","实测未达标最高 95 分，未到达记零分。")]
  ]) {
    const line=addText(explain,"p");
    addText(line,"b",k); addText(line,"span",v);
  }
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
  const t = g.by_task[taskKey], taskRows = batch.filter(e=>e.task===taskKey);
  const status = !g.complete ? tr("Incomplete","未完成") : !g.full_budget ? tr("Short budget","短预算") : "";
  word("card-run",[first.checkpoint || first.method,first.variant === "default" ? "" : first.variant,
    first.robot==="ac" ? "AC-One" : first.robot, first.control_hz && first.control_hz+" Hz",status,
    !g.complete && g.graded+" / "+g.planned].filter(Boolean).join("  /  "));
  word("card-title",tasks.length===1 ? title(taskKey) : tr("Evaluation","评测"));
  const zone = $("point-summary");
  zone.replaceChildren();
  if (tasks.length>1) {
    const group = scoreBox(zone,"task-picker");
    const taskSelect = node("select");
    taskSelect.setAttribute("aria-label",tr("Task","任务"));
    for (const k of tasks) taskSelect.add(new Option(title(k)+"  ·  "+decimal(g.by_task[k].task_score),k));
    taskSelect.value = taskKey;
    taskSelect.onchange = () => { taskKey=taskSelect.value; focusID=null; drawScorecard(); };
    addText(group,"span",tr("Task","任务")); group.append(taskSelect);
    addText(group,"span",tr("Functional SR","功能成功率")+" "+percent(t.functional_rate)+"  ·  "+
      tr("Safety compliance","安全合规率")+" "+percent(t.safety_rate)+"  ·  "+
      tr("Scored","已评分")+" "+t.graded+" / "+t.planned,"point-muted");
  }
  const stats=scoreBox(zone,"score-line");
  for (const [k,v,extra] of [
    [tr("Functional SR","功能成功率"),percent(g.functional_rate),
      tasks.length>1 ? tr("Task average","任务等权") : g.functional_rate == null ? "" : g.passed+" / "+g.planned],
    [tr("MILLI score","综合分"),decimal(g.milli_score),"/ 100"],
    [tr("Task score","任务分"),decimal(t.task_score),"/ 100"],
    [tr("Safety compliance","安全合规率"),percent(g.safety_rate),tasks.length>1 ? tr("Task average","任务等权") : ""]
  ]) {
    const block=scoreBox(stats,"statistic");
    addText(block,"span",k);
    const readout=scoreBox(block,"readout");
    addText(readout,"strong",v);addText(readout,"small",extra);
  }
  const panel = scoreBox(zone,"capabilities");
  for (const [i,[key,n]] of Object.entries(dimensions).entries()) {
    const line=scoreBox(panel,"capability");
    line.dataset.axis=key;
    const applies=batch.some(e=>e.v2.groups[key]!=="N/A");
    addText(line,"b","MILLI"[i]);
    const name=scoreBox(line,"axis-name");
    addText(name,"strong",label(n));
    addText(name,"span",applies ? decimal(g.dimension_scores[key]) : na());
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
  addText(above,"span",episodeCount(list.length),"point-muted");
  const graph=scoreBox(chart,"point-graph");
  const scale=scoreBox(graph,"point-scale");
  for (const t of [100,75,50,25,0]) addText(scale,"span",t);
  const scroll=scoreBox(graph,"point-scroll");
  const bars=scoreBox(scroll,"point-bars");
  bars.style.minWidth=(list.length*14)+"px";
  const top=list.reduce((a,b)=>(a.points.episode_score??-1)>=(b.points.episode_score??-1)?a:b);
  const focus = list.find(v=>v.episode_id===focusID) || top;
  function select(e) {
    focusID=e.episode_id;
    for (const b of bars.children) b.setAttribute("aria-pressed",String(b.dataset.id===focusID));
    fitSeeds();
    side.replaceChildren();
    const header = scoreBox(side,"point-between");
    addText(header,"h2",e.seed==null ? e.case_key : tr("Seed ","种子 ")+e.seed);
    addText(header,"strong",decimal(e.points.episode_score),"picked-score");
    const media = e.global_video || Object.keys(e.inputs).length;
    if (media) {
      const preview = button("",()=>{ choose(e); location.hash="review"; });
      preview.className="preview";
      preview.setAttribute("aria-label",tr("Replay","回放"));
      if (e.terminal) {
        const img=addText(preview,"img");
        img.alt=""; img.src=e.terminal;
        img.onerror=()=>{img.hidden=true;};
      }
      const control=addText(preview,"span");
      control.append(icon("play"));
      side.append(preview);
    }
    const actions=scoreBox(side,"point-between selected-actions");
    addText(actions,"span",outcome(e),badge(e));
    addText(actions,"span",tr("Safety","安全合规")+" · "+stateName(e.v2.groups.safety),"point-muted");
    actions.append(button(tr("Details","详情")+" →",()=>detail(e)));
    if (!media) addText(side,"p",e.points.score_reason?pointReason(e.points):tr("Missing video","缺少视频"));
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
  const below=scoreBox(chart,"point-between point-caption");
  addText(below,"span",tr("Seed","种子"));
  addText(below,"span",tr("Best score ","最高分 ")+decimal(top.points.episode_score));
}
function drawCriteria(list) {
  const zone=$("point-evidence");
  zone.replaceChildren();
  const specs = taskCriteria(list[0].task);
  drawCheckTable(zone,list,tr("Checks","判据"),specs.filter(r => r.group !== "safety"));
  drawCheckTable(zone,list,tr("Safety","安全合规"),specs.filter(r => r.group === "safety"));
}
function drawCheckTable(zone,list,heading,specs) {
  if (!specs.length) return;
  addText(zone,"h2",heading);
  const grid=scoreBox(zone,"point-panel point-checks");
  const columns=scoreBox(grid,"point-check-row point-labels");
  const states=["PASS","FAIL","NOT_REACHED","UNKNOWN"];
  for (const t of [tr("Check","判据"),tr("Breakdown","判定分布"),tr("Pass","通过"),tr("Fail","失败"),
     tr("Unreached","未到达"),tr("Other","其他")]) addText(columns,"span",t);
  const task=list[0].task;
  if (task==="rj45") {
    const order=["feed_lift","audit_depth","depth","pins","latch","released","pull","free","motion_safe"];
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
    const category = label(publicGroups[r.group]);
    addText(det,"p",[r.key,category,physicalRule(r)].join("  ·  "));
  }
}
