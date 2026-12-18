"use strict";
// Each row in labels.json and tasks.json follows this order. English and
// Simplified Chinese are paired at the call site and in data-t attributes.
const locales = ["ja","ko","fr","de","es"];
const strings = JSON.parse(document.getElementById("locale-data").textContent);
const requested = new URLSearchParams(location.search).get("lang");
let language = ["en","zh-CN",...locales].includes(requested) ? requested : "en";
function tr(en, cn) {
  if (language === "zh-CN") return cn ?? en;
  if (language === "en") return en;
  const key = en.trim(), value = strings.labels[key]?.[locales.indexOf(language)];
  return value ? en.replace(key,value) : en;
}
function term(text) {
  if (language === "zh-CN") return text;
  return strings.terms[text] ?? text;
}
function physicalRule(r) {
  return [r.requirement,r.unit,r.window].map(term).join(" · ");
}
function formatted(value, digits) {
  return value == null || !Number.isFinite(value) ? "—" :
    value.toLocaleString(language,{minimumFractionDigits:digits,maximumFractionDigits:digits,useGrouping:false});
}
// Translate the explanatory text only. The original formula, measurements
// and credit are preserved in the report payload and the JSON export.
const fragments = Object.entries(strings.formulas || {}).sort(([a],[b]) => b.length-a.length);
function formulaText(value) {
  if (language === "zh-CN") return value;
  for (const [key,text] of fragments) value=value.replaceAll(key,text);
  return value;
}
function checkReason(c, status, v) {
  if (!c.reason) return "";
  if (v.score_status !== "scored") return outcome(v);
  if (c.blocked_by.length) return tr("Requires","前置条件")+" · "+c.blocked_by.join(", ");
  return ({
    NOT_REACHED:tr("Stage not reached","未进入该阶段"),
    UNKNOWN:tr("Insufficient evidence","证据不足"),
    INVALID:tr("Invalid evidence","记录异常")
  })[status] || "";
}
