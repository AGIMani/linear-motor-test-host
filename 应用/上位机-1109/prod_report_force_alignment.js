// Offline results and original curves share the same chart axes and series styles.
(() => {
    "use strict";
    const finite = Number.isFinite;
    const format = (value, digits = 3) => finite(value) ? value.toFixed(digits) : "—";
    const id = name => document.getElementById(name);
    function svgElement(parent, tag, attrs, text) {
        const node = document.createElementNS("http://www.w3.org/2000/svg", tag);
        for (const [key, value] of Object.entries(attrs)) node.setAttribute(key, value);
        if (text !== undefined) node.textContent = text;
        parent.append(node);
        return node;
    }

    function yTicks(low, high, count, integers) {
        const rough = (high - low) / count;
        const scale = 10 ** Math.floor(Math.log10(rough));
        const step = Math.max(integers ? 1 : 0, [1, 2, 5, 10].find(n => n * scale >= rough) * scale);
        const values = [];
        for (let i = Math.ceil(low / step); i <= Math.floor(high / step); i++)
            values.push(Number((i * step).toPrecision(8)));
        return values;
    }

    function renderChart(svg, traces, force, selected) {
        svg.replaceChildren();
        const visible = traces.filter(t => !selected.size || selected.has(t.speed));
        const hasPoint = t => t.points.some(p => finite(p.x) && finite(p.y));
        svg.parentElement.hidden = !visible.some(hasPoint);
        svg.reportPlot = null;
        if (svg.parentElement.hidden) return;
        // Speeds share one coordinate system within each raw or compensated chart.
        const points = traces.flatMap(t => t.points).filter(p => finite(p.x) && finite(p.y));
        let xmin = Infinity, xmax = -Infinity, ymin = force ? 0 : Infinity, ymax = force ? 0 : -Infinity;
        for (const p of points) {
            xmin = Math.min(xmin, p.x); xmax = Math.max(xmax, p.x);
            ymin = Math.min(ymin, p.y); ymax = Math.max(ymax, p.y);
        }
        xmin = Math.floor(xmin); xmax = Math.ceil(xmax);
        if (xmin === xmax) { xmin--; xmax++; }
        const height = 312, left = 70, top = 12, bottom = height - 46;
        const labelChars = Math.max(String(xmin).length, String(xmax).length);
        const minWidth = left + 18 + (xmax - xmin) * (8 * labelChars + 8);
        const width = Math.max(900, minWidth), right = width - 18;
        svg.style.minWidth = minWidth + "px";
        svg.setAttribute("viewBox", "0 0 " + width + " " + height);
        const pad = (ymax - ymin) * .07 || 1;
        ymin -= pad; ymax += pad;
        const names = {forward:"去程力", backward:"回程力", cogging:"齿槽力", friction:"有符号动摩擦力",
            "outbound-sin":"Sin 去程", "return-sin":"Sin 回程", "outbound-cos":"Cos 去程", "return-cos":"Cos 回程"};
        svg.reportPlot = {
            xlabel:force ? "工件相对位置 / mm" : "磁栅实测位置 / mm", xUnit:"mm",
            ylabel:force ? "力 / N" : "原始 ADC / counts", yUnit:force ? "N" : "counts",
            xlim:[xmin,xmax], ylim:[ymin,ymax], zero:force,
            traces:visible.map(trace => ({...trace, label:names[trace.name] + " · " + trace.label, marker:"circle"}))
        };
        const x = pos => left + (pos - xmin) / (xmax - xmin) * (right - left);
        const y = val => bottom - (val - ymin) / (ymax - ymin) * (bottom - top);
        for (let v = xmin; v <= xmax; v++) {
            svgElement(svg, "line", {x1:x(v), x2:x(v), y1:top, y2:bottom, stroke:"#e3e8ec"});
            svgElement(svg, "text", {x:x(v), y:bottom + 16, "text-anchor":"middle", "font-size":12}, v);
        }
        for (const v of yTicks(ymin, ymax, Math.floor((bottom - top) / 18), !force)) {
            svgElement(svg, "line", {x1:left, x2:right, y1:y(v), y2:y(v), stroke:"#e3e8ec"});
            svgElement(svg, "text", {x:left - 7, y:y(v) + 4, "text-anchor":"end", "font-size":12}, v);
        }
        svgElement(svg, "rect", {x:left, y:top, width:right-left, height:bottom-top, fill:"none", stroke:"#8294a4"});
        svgElement(svg, "text", {x:(left+right)/2, y:height-5, "text-anchor":"middle", "font-size":14},
                   force ? "工件相对位置 / mm" : "磁栅实测位置 / mm");
        svgElement(svg, "text", {transform:"translate(15 " + ((top + bottom) / 2) + ") rotate(-90)",
                                 "text-anchor":"middle", "font-size":14}, force ? "力 / N" : "原始 ADC / counts");
        if (force) svgElement(svg, "line", {x1:left, x2:right, y1:y(0), y2:y(0), stroke:"#d62728", "stroke-width":2, "data-zero":"0"});
        for (const trace of visible) {
            const group = svgElement(svg, "g", {"data-speed":trace.label, "data-series":trace.name});
            let path = "", lastValid = false;
            for (const p of trace.points) {
                if (!finite(p.x) || !finite(p.y)) { lastValid = false; continue; }
                const px = x(p.x), py = y(p.y);
                path += (lastValid && p.joined ? "L" : "M") + px.toFixed(3) + " " + py.toFixed(3) + " ";
                svgElement(group, "circle", {cx:px, cy:py, r:1.55, fill:trace.color});
                lastValid = true;
            }
            svgElement(group, "path", {d:path, fill:"none", stroke:trace.color, "stroke-width":1.7,
                                       "stroke-dasharray":trace.dashed ? "7 4" : "none"});
        }
    }
    function compensated(run) {
        return run.status === "applied" && finite(run.delay_s);
    }
    function stateName(run) {
        if (compensated(run)) return "已补偿";
        return run.status === "no_shift" ? "无需补偿" : "未补偿";
    }
    function milliseconds(run) {
        return compensated(run) ? run.delay_s * 1000 : run.status === "no_shift" ? 0 : null;
    }
    function spatial(run) {
        return ["applied", "no_shift", "measured_position"].includes(run.force_alignment?.status);
    }
    function forceState(run) {
        const a = run.force_alignment || {};
        if (a.status === "applied") return "已对称平移";
        if (a.status === "no_shift") return "无需平移";
        if (a.status === "measured_position") return "磁栅实测位置配对（未平移）";
        return "原始参考 · " + (a.reason || "缺少可核实的位置对齐结果");
    }
    function displayed(run, key, raw = false) {
        const processed = key === "pairs" ? spatial(run) : compensated(run);
        return ((!raw && processed) ? run[key] : run["raw_" + key]) || [];
    }
    function hasSamples(run, raw = false) {
        const native = (raw || !spatial(run)) && run.raw_roundtrip;
        return (native && ["outbound", "return"].some(d => (native[d] || []).some(p => finite(p.x) && finite(p.y))))
            || displayed(run, "pairs", raw).some(p => p.valid) || displayed(run, "hall", raw).some(p => finite(p.x));
    }
    function legendLabel(run, raw = false, force = true) {
        return raw || (force ? spatial(run) : compensated(run) || run.status === "no_shift")
            ? run.label : run.label + "（原始）";
    }
    function tracesFor(runs, first, second, force, raw = false) {
        return runs.flatMap(run => [first, second].map((name, index) => {
            const direction = index ? "return" : "outbound";
            let points;
            if (force && first === "forward" && (raw || !spatial(run)) && run.raw_roundtrip) {
                points = run.raw_roundtrip[direction] || [];
            } else {
                const data = force ? displayed(run, "pairs", raw) : displayed(run, "hall", raw).filter(p => p.direction === direction);
                points = data.map(p => ({x:p.x, y:force && !p.valid ? null : p[name], joined:p.joined === true}));
            }
            return {label:legendLabel(run, raw, force), speed:run.requested, color:run.color, name:force ? name : direction + "-" + name,
                    dashed:Boolean(index), points};
        }));
    }
    function summaryFields(run) {
        const delay = milliseconds(run), usable = compensated(run) || run.status === "no_shift";
        const pairs = displayed(run, "pairs").filter(p => p.valid && finite(p.cogging) && finite(p.friction));
        const m = run.metrics || {}, coverage = run.force_coverage || {}, a = run.force_alignment || {};
        const status = stateName(run) + (!compensated(run) && (run.reason || run.error) ? " · " + (run.reason || run.error) : "");
        const change = (before, after, digits) => finite(before) || finite(after)
            ? format(before, digits) + " → " + (usable ? format(after, digits) : "—") : "—";
        const separateADC = finite(m.hall_sin_rms_before) || finite(m.hall_cos_rms_before);
        const adc = separateADC
            ? "Sin " + change(m.hall_sin_rms_before, m.hall_sin_rms_after, 2)
                 + "\nCos " + change(m.hall_cos_rms_before, m.hall_cos_rms_after, 2)
            : finite(m.hall_rms_before) ? "Sin/Cos 联合 " + change(m.hall_rms_before, m.hall_rms_after, 2) : "—";
        let lo = Infinity, hi = -Infinity, absSum = 0;
        for (const p of pairs) {
            lo = Math.min(lo,p.cogging); hi = Math.max(hi,p.cogging); absSum += Math.abs(p.friction);
        }
        const shifts = spatial(run) ? format(a.outbound_shift_mm) + " / " + format(a.return_shift_mm) : "—";
        const coverageText = (coverage.raw_pairs ?? "—") + " → " + (spatial(run) ? coverage.pairs ?? "—" : "—");
        return [forceState(run), shifts, coverageText, status, format(delay, 1), adc,
                pairs.length ? format(hi-lo) : "—", pairs.length ? format(absSum/pairs.length) : "—"];
    }
    const csvHeader = ["设定速度mm/s", "指令速度mm/s", "力位置对齐", "去程平移mm", "回程平移mm", "霍尔时间补偿状态", "霍尔等效延时ms", "记录类型",
        "方向", "磁栅位置mm", "有效性", "去程力N", "回程力N", "齿槽力N", "有符号动摩擦力N",
        "原始磁栅位置mm", "Sin原始ADC", "Cos原始ADC", "采样段", "测点序号", "说明"];
    function csvText(runs) {
        const rows = [csvHeader];
        for (const run of runs) {
            const a = run.force_alignment || {};
            const head = [run.requested, run.actual, forceState(run), a.outbound_shift_mm, a.return_shift_mm,
                          stateName(run), milliseconds(run)];
            if (!hasSamples(run)) {
                const status = [...head, "档位状态"];
                status[csvHeader.length-1] = run.reason || run.error;
                rows.push(status);
                continue;
            }
            const desc = compensated(run) ? "时间补偿" : "原始";
            if (!spatial(run) && run.raw_roundtrip) {
                for (const direction of ["outbound", "return"]) {
                    const outbound = direction === "outbound";
                    for (const p of run.raw_roundtrip[direction] || []) {
                        const valid = finite(p.x) && finite(p.y);
                        rows.push([...head, "原始去回程单次力", outbound ? "去程" : "回程", p.x, valid ? "有效" : "无有效测点",
                                   outbound ? p.y : null, outbound ? null : p.y]);
                    }
                }
            }
            for (const p of displayed(run, "pairs")) {
                const values = p.valid ? [p.forward,p.backward,p.cogging,p.friction] : [null,null,null,null];
                rows.push([...head, a.status === "measured_position" ? "实测位置配对力" : spatial(run) ? "位置对齐力" : "原始参考力", null, p.x, p.valid ? "有效" : "无有效配对", ...values,null,null,null,null,null,a.reason || ""]);
            }
            const hallKey = p => [p.capture_segment, p.direction, p.point_index].join("|");
            const raw = new Map((run.raw_hall || []).map(p => [hallKey(p), p]));
            for (const p of displayed(run, "hall")) {
                const original = raw.get(hallKey(p));
                rows.push([...head, desc + "霍尔",p.direction === "outbound" ? "去程" : "回程",
                    p.x,finite(p.x) ? "有效" : "缺少位置",null,null,null,null,
                    original && original.x,p.sin,p.cos,p.capture_segment,p.point_index,run.reason || run.error]);
            }
        }
        return rows.map(row => csvHeader.map((_, i) => '"' + String(row[i] ?? "").replaceAll('"','""') + '"')
            .join(",")).join("\r\n");
    }
    function showLegend(legend, runs) {
        legend.replaceChildren();
        for (const {label, color} of runs) {
            const key = document.createElement("span"), swatch = document.createElement("i");
            key.className = "speed-key"; swatch.className = "swatch"; swatch.style.borderColor = color;
            key.append(swatch, document.createTextNode(label));
            legend.append(key);
        }
    }

    function renderHallChart(runs, raw, selected) {
        const traces = [], keys = [];
        runs.forEach(run => {
            // A running older host can still supply a snapshot without channel colors.
            const colors = run.hall_colors || [run.color, "#A45335"];
            ["sin", "cos"].forEach((channel, channelIndex) => {
                const series = tracesFor([run], channel, channel, false, raw);
                if (!series.some(s => s.points.some(p => finite(p.x) && finite(p.y)))) return;
                const color = colors[channelIndex];
                const channelLabel = channel === "sin" ? "Sin" : "Cos";
                keys.push({label:channelLabel + " · " + legendLabel(run, raw, false), color});
                for (const trace of series) traces.push({...trace, color});
            });
        });
        showLegend(id("force-hall-legend"), keys);
        renderChart(id("aligned-hall-adc"), traces, false, selected);
    }

    function bindSpeedFilter(runs, selected, refresh) {
        const filter = id("force-speed-filter"), all = id("force-speed-all");
        const choices = new Map(runs.filter(run => finite(run.requested)).map(run => [run.requested, run]));
        if (choices.size < 2) return;
        const buttons = new Map();
        function apply() {
            if (selected.size === choices.size) selected.clear();
            all.setAttribute("aria-pressed", String(!selected.size));
            for (const [speed, button] of buttons)
                button.setAttribute("aria-pressed", String(selected.has(speed)));
            refresh();
        }
        all.addEventListener("click", () => { selected.clear(); apply(); });
        for (const [speed, run] of choices) {
            const button = document.createElement("button");
            button.type = "button";
            button.dataset.speed = speed;
            button.setAttribute("aria-pressed", "false");
            button.style.setProperty("--speed-color", run.color);
            button.textContent = speed + " mm/s";
            button.title = run.label;
            button.addEventListener("click", () => {
                if (selected.has(speed)) selected.delete(speed);
                else selected.add(speed);
                apply();
            });
            buttons.set(speed, button);
            filter.append(button);
        }
        filter.hidden = false;
    }

    function positionSpeedFilter() {
        const image = id("hall-position-plot");
        if (!image) return () => {};
        const original = image.getAttribute("src"), empty = id("hall-position-empty");
        const notes = document.querySelectorAll("[data-position-note]");
        let drawing;
        return selected => {
            image.dataset.reportSpeeds = [...selected].join(",");
            let visible = true;
            if (!selected.size) {
                if (image.getAttribute("src") !== original) image.setAttribute("src", original);
            } else if (image.hasAttribute("data-position-speed")) {
                visible = selected.has(Number(image.dataset.positionSpeed));
            } else {
                if (!drawing) {
                    const bytes = Uint8Array.from(atob(original.slice(original.indexOf(",") + 1)), c => c.charCodeAt(0));
                    drawing = new DOMParser().parseFromString(new TextDecoder().decode(bytes), "image/svg+xml");
                }
                visible = false;
                for (const group of drawing.querySelectorAll('g[id^="speed_"]')) {
                    const show = selected.has(Number(group.id.split("_")[1]));
                    if (show) group.removeAttribute("display");
                    else group.setAttribute("display", "none");
                    visible ||= show;
                }
                if (visible) {
                    const xml = new XMLSerializer().serializeToString(drawing.documentElement);
                    image.src = "data:image/svg+xml;charset=utf-8," + encodeURIComponent(xml);
                }
            }
            image.hidden = !visible;
            empty.hidden = visible;
            for (const note of notes)
                note.hidden = selected.size > 0 && !selected.has(Number(note.dataset.positionNote));
        };
    }

    if (typeof document === "undefined") {
        if (typeof module !== "undefined") module.exports = {csvText, tracesFor, summaryFields};
        return;
    }
    function initialize() {
        const data = JSON.parse(id("force-alignment-data").textContent);
        const view = id("time-compensation"), toggle = id("force-original");
        const originalBlocks = document.querySelectorAll("[data-force-original]");
        const runs = data.runs;
        const selected = new Set();
        const showPosition = positionSpeedFilter();
        const accepted = runs.filter(run => spatial(run) && displayed(run, "pairs").some(p => p.valid));
        const rawOnly = !accepted.length && !runs.some(run => compensated(run) && displayed(run, "hall").length);
        const results = id("force-results");
        for (const run of runs) {
            const row = results.insertRow(), heading = document.createElement("th");
            heading.scope = "row"; heading.textContent = run.label; row.append(heading);
            for (const value of summaryFields(run)) row.insertCell().textContent = value;
        }
        function showView(raw) {
            const withSamples = runs.filter(run => hasSamples(run, raw));
            const hasSelected = withSamples.some(run => !selected.size || selected.has(run.requested));
            view.dataset.view = raw ? "raw" : "compensated";
            id("force-view-title").textContent = raw ? "力与霍尔的原始图像" : "去回程力位置对齐与霍尔时间补偿结果";
            toggle.hidden = rawOnly;
            toggle.textContent = raw ? "返回对齐结果" : "查看原始图像";
            id("force-download").hidden = raw || !runs.some(run => hasSamples(run));
            id("force-download").textContent = runs.length>1 ? "下载全部速度的结果 CSV" : "下载结果 CSV";
            id("force-summary").hidden = raw && !rawOnly;
            for (const block of originalBlocks) block.hidden = !raw;
            id("force-progress").textContent = raw
                ? (rawOnly ? "本轮显示可核实的原始数据。" : "当前显示按原始磁栅位置计算的结果。")
                : "去回程力在共同位置取半和为齿槽力、半差为有符号动摩擦力。仅确认存在错位时，两程各平移 50%。"
                    + "有位置对齐结果 " + accepted.length + " / " + runs.length + " 档。";
            id("force-plots").hidden = !hasSelected;
            id("force-speed-empty").hidden = !selected.size || hasSelected;
            const pairedOnly = withSamples.filter(run => (raw || !spatial(run)) && !run.raw_roundtrip && (run.raw_pairs || []).some(p => p.valid));
            id("force-roundtrip-caption").textContent = "去程力与回程力（实线 / 虚线）"
                + (pairedOnly.length ? " · " + pairedOnly.map(run => run.label).join("、") + " 使用原始配对点" : "");
            const forceKeys = withSamples.map(run => ({label:legendLabel(run, raw), color:run.color}));
            showLegend(id("force-legend"), [...forceKeys, {label:"0 N 基准线", color:"#d62728"}]);
            renderChart(id("aligned-roundtrip"), tracesFor(withSamples, "forward", "backward", true, raw), true, selected);
            renderChart(id("aligned-components"), tracesFor(withSamples, "cogging", "friction", true, raw), true, selected);
            renderHallChart(withSamples, raw, selected);
        }
        bindSpeedFilter(runs, selected, () => {
            showPosition(selected);
            showView(view.dataset.view === "raw");
        });
        showView(rawOnly);
        view.hidden = false;
        toggle.addEventListener("click", () => showView(view.dataset.view !== "raw"));
        function openFromLink() {
            if (location.hash !== "#time-compensation") return;
            if (!rawOnly && view.dataset.view === "raw") showView(false);
            view.scrollIntoView();
        }
        window.addEventListener("hashchange", openFromLink);
        openFromLink();
        id("force-download").addEventListener("click", () => {
            const url = URL.createObjectURL(new Blob(["\ufeff", csvText(runs)], {type:"text/csv;charset=utf-8"}));
            const a = document.createElement("a"); a.href = url; a.download = data.filename || "力位置对齐与霍尔时间补偿.csv";
            document.body.append(a); a.click(); a.remove(); setTimeout(() => URL.revokeObjectURL(url), 1000);
        });
    }
    if (document.readyState === "loading") document.addEventListener("DOMContentLoaded", initialize, {once:true});
    else initialize();
})();
