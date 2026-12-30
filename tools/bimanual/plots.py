"""Local-only static plots and a scrubbable, self-contained HTML report."""

from __future__ import annotations

from html import escape
import json
import numpy as np

COLORS = {"XX": "#135fbe", "GG": "#af4c0b", "XG": "#008275", "GX": "#8946ad"}


def report(out, arrays, info, values, rows):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    t = arrays["time_s"]
    seg = arrays["segment"]
    q = info["capture"]["quality"]
    demo = info["capture"].get("synthetic")
    fields = [
        ("relative_motion_mm", "Relative vector / change from segment start"),
        ("relative_absolute_mm", "Relative vector / absolute error"),
        ("midpoint_motion_mm", "Midpoint / change from segment start"),
        ("fingertip_mm", "Fingertips / RMS over ten tips"),
    ]
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.5), sharex=True)
    idx = np.flatnonzero(np.diff(seg)) + 1
    for ax, (field, title) in zip(axes.ravel(), fields):
        for pair, series in values.items():
            ax.plot(
                np.insert(t, idx, np.nan),
                np.insert(series[field], idx, np.nan),
                label=pair,
                color=COLORS[pair],
                lw=1.5,
            )
        ax.set_title(title, loc="left", color="#152e41", size=11, weight="bold", pad=10)
        ax.set_ylim(bottom=0)
        ax.set_ylabel("Error (mm)")
        ax.grid(axis="y", color="#d6e1e6", linewidth=0.6)
        ax.spines[["top", "right"]].set_visible(False)
    for ax in axes[1, :]:
        ax.set_xlabel("Time (s)")
    tag = "SYNTHETIC INPUT" if demo else "MODEL ESTIMATE"
    fig.text(0.066, 0.945, "MORLA    /    Bimanual motion", size=16, color="#152e41", weight="bold")
    fig.text(
        0.066,
        0.903,
        f"{tag}     {len(t)} frames    /    segments: {q['segments']}    /    "
        f"{info['hand_solver']}    /    wrist: {info['wrist_source']}",
        size=9,
        color="#456477",
    )
    fig.legend(
        *axes[0, 0].get_legend_handles_labels(),
        ncol=4,
        loc="upper right",
        bbox_to_anchor=(0.96, 0.987),
        frameon=False,
    )
    fig.subplots_adjust(left=0.07, right=0.965, top=0.81, bottom=0.10, hspace=0.42, wspace=0.22)
    fig.savefig(out / "curves.png", dpi=145)
    plt.close(fig)

    def pack(a):
        return np.round(a, 4).tolist()

    # Store plain numeric chart samples only. Recording labels are escaped as text.
    keys = (
        "relative_motion_mm",
        "relative_absolute_mm",
        "midpoint_motion_mm",
        "fingertip_mm",
        "target_separation_mm",
        "model_separation_mm",
        "left_opening_error_mm",
        "right_opening_error_mm",
    )
    drift_options = ""
    if info["static_side"]:
        keys += ("still_drift_mm", "human_still_drift_mm")
        drift_options = (
            '<option value="still_drift_mm">静止侧模型漂移</option>'
            '<option value="human_still_drift_mm">静止侧人手漂移</option>'
        )
    chart = {p: {k: pack(series[k]) for k in keys} for p, series in values.items()}
    payload = json.dumps(
        dict(t=pack(t), seg=seg.tolist(), chart=chart, colors=COLORS),
        separators=(",", ":"),
        allow_nan=False,
    )
    table = ""
    for row in rows:
        pair = row["pair"]
        table += f'<tr><th style="color:{COLORS[pair]}">{pair}</th>'
        for field in (
            "relative_motion_rmse_mm",
            "relative_absolute_rmse_mm",
            "midpoint_motion_rmse_mm",
            "fingertip_rmse_mm",
            "pinch_center_rmse_mm",
            "wrist_rmse_mm",
            "still_drift_max_mm",
            "human_still_drift_max_mm",
        ):
            v = row[field]
            table += "<td>" + ("—" if v is None else f"{v:.2f}") + "</td>"
        table += "</tr>"
    wrist = (
        "使用人体腕姿代理机器人腕姿，未测量腕部跟踪误差。"
        if info["wrist_source"] == "human_proxy"
        else "手腕来自外部同步轨迹，手指仍为模型预测。"
    )
    axes_note = "默认掌轴" if isinstance(info["calibration"], str) else "自定义固定掌轴"
    html = (
        out_template()
        .replace("@@DRIFT@@", drift_options)
        .replace("@@TABLE@@", table)
        .replace("@@DATA@@", payload)
        .replace(
            "@@QUALITY@@",
            f"{len(t)} 帧　/　{t[-1]:.2f} 秒　/　{q['segments']} 段　/　"
            f"配对率 {q['paired_fraction']:.1%}　/　P95 时差 {q['p95_skew_ms']:.2f} ms",
        )
        .replace("@@TYPE@@", "合成演示 · 不用于实验" if demo else "离线运动学估算")
        .replace("@@BASIS@@", axes_note + " · " + wrist)
        .replace("@@NAME@@", escape(info["capture"]["label"]))
    )
    (out / "report.html").write_text(html, encoding="utf8")


def out_template():
    return """<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>MORLA · 双手评估</title>
<style>
*{box-sizing:border-box}body{margin:auto;max-width:1120px;font:15px/1.65 system-ui,sans-serif;background:#f2f6f8;color:#132c3e;padding:28px 16px}
header,.row{display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:10px}
header{letter-spacing:.05em;font-weight:700}strong{color:#a14609;background:#fff0df;padding:3px 12px;border-radius:4px}
h1{margin:22px 0 0;overflow-wrap:anywhere;font-size:28px}h2{font-size:18px;margin:0}p{color:#475d70;margin:5px 0 12px}
section{padding:20px 22px;background:white;border:1px solid #dce6eb;border-radius:12px;margin:19px auto}
aside{overflow:auto}table{min-width:780px;width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}
th,td{padding:10px 7px;border-bottom:1px solid #e8eef0;text-align:right}th:first-child{text-align:left}thead{font-size:13px;color:#557083}
a{color:#155ca7;text-decoration:none;margin-right:16px}select{background:white;color:#173748;border:1px solid #b6c9d6;border-radius:6px;padding:7px 12px}
canvas{width:100%;display:block;height:280px;cursor:crosshair}input{width:100%;accent-color:#137a78}
#labels{display:flex;column-gap:24px;flex-wrap:wrap;font-weight:650;font-variant-numeric:tabular-nums}small{color:#597080}
</style>
<header><span>MORLA　/　双手运动评估</span><strong>@@TYPE@@</strong></header>
<h1>@@NAME@@</h1><p>@@QUALITY@@</p>
<section><div class="row"><h2>逐帧曲线</h2>
<select id="metric" aria-label="选择指标">
<option value="relative_motion_mm">相对运动误差</option><option value="relative_absolute_mm">相对向量绝对误差</option>
<option value="midpoint_motion_mm">整体中点运动误差</option><option value="fingertip_mm">十指尖均方根误差</option>
<option value="target_separation_mm">人手两捏合中心间距</option><option value="model_separation_mm">模型两捏合中心间距</option>
<option value="left_opening_error_mm">左手开口误差</option><option value="right_opening_error_mm">右手开口误差</option>
@@DRIFT@@</select></div>
<canvas id="chart"></canvas><input type="range" min="0" id="cursor" value="0" aria-label="查看帧">
<div class="row"><span id="labels"></span><small id="stamp"></small></div></section>
<section><div class="row"><h2>片段汇总</h2><small>单位 mm · 其余为 RMSE，静止漂移为最大值</small></div>
<aside><table><thead><tr><th>左右手</th><th>相对运动</th><th>绝对相对误差</th><th>中点运动</th>
<th>十指尖</th><th>捏合中心</th><th>腕部跟踪</th><th>静止侧模型漂移</th><th>静止侧人手漂移</th></tr></thead>
<tbody>@@TABLE@@</tbody></table></aside>
<p>X 为 XHand，G 为 Gaia Hand 20。首字母代表左手。相对运动以每段首帧为参考，绝对相对误差保留初值。断流分段。</p>
<p>@@BASIS@@ 未指定静止侧时漂移留空。指尖位置来自关节目标的正运动学，无法推断接触、抓持成功或实机跟踪精度。</p>
<a href="summary.csv">汇总 CSV</a><a href="frames.csv">逐帧 CSV</a><a href="curves.png">静态图</a><a href="meta.json">实验元数据</a></section>
<script>
const {t,chart,seg,colors}=@@DATA@@;
const byId=id=>document.getElementById(id), c=byId('chart'), g=c.getContext('2d'), range=byId('cursor'), metric=byId('metric');
range.max=t.length-1;
function draw(){
 const d=window.devicePixelRatio||1,w=c.clientWidth,h=c.clientHeight;
 c.width=w*d;c.height=h*d;g.scale(d,d);g.font='12px system-ui';
 const k=+range.value,key=metric.value, fields=Object.entries(chart),tot=t[t.length-1]||1;
 let hi=.1; for(let [,v] of fields) for(let n of v[key])hi=Math.max(hi,n);
 hi=Math.ceil(hi*1.06);
 const X=x=>48+(w-68)*x/tot,Y=y=>h-35-(h-65)*y/hi;
 g.fillStyle='#506a7d';g.fillText('mm',10,16);g.textAlign='right';
 for(let i=0;i<=4;i++){const y=hi*i/4;g.fillText(y.toFixed(1),40,Y(y)+4);g.fillStyle='#dde8ed';g.fillRect(48,Y(y),w-68,1);g.fillStyle='#506a7d'}
 g.textAlign='center';for(let i=0;i<=4;i++)g.fillText((tot*i/4).toFixed(2)+'s',X(tot*i/4),h-10);
 g.fillRect(X(t[k]),18,1,h-50);byId('labels').replaceChildren();
 for(const [p,v] of fields){
   const a=v[key];g.strokeStyle=colors[p];g.lineWidth=2;g.beginPath();
   t.forEach((x,i)=>i&&seg[i]==seg[i-1]?g.lineTo(X(x),Y(a[i])):g.moveTo(X(x),Y(a[i])));g.stroke();
   g.fillStyle=colors[p];g.beginPath();g.arc(X(t[k]),Y(a[k]),4,0,Math.PI*2);g.fill();
   let b=document.createElement('span');b.textContent=p+'  '+a[k].toFixed(2);b.style.color=colors[p];byId('labels').append(b)
 }
 byId('stamp').textContent='片段 '+(seg[k]+1)+' · 帧 '+k+' · '+t[k].toFixed(3)+' s'
}
c.onpointermove=e=>{let x=(e.offsetX-48)/(c.clientWidth-68)*t[t.length-1],lo=0,hi=t.length-1;
while(lo<hi){let mid=(lo+hi)>>1;if(t[mid]<x)lo=mid+1;else hi=mid}
range.value=lo>0&&x-t[lo-1]<t[lo]-x?lo-1:lo;draw()};
range.oninput=metric.onchange=window.onresize=draw;draw()
</script></html>"""
