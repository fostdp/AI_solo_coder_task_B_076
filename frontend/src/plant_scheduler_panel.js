function riskBarClass(risk) {
    if (risk < 0.3) return 'green';
    if (risk < 0.6) return 'yellow';
    return 'red';
}

function riskBadgeClass(risk) {
    if (risk < 0.15) return 'badge-none';
    if (risk < 0.45) return 'badge-incipient';
    if (risk < 0.75) return 'badge-critical';
    return 'badge-developed';
}

function riskLabel(risk) {
    if (risk < 0.15) return '低';
    if (risk < 0.45) return '中';
    if (risk < 0.75) return '高';
    return '极高';
}

function buildDemandControl(demand) {
    return '<div class="card" style="margin-bottom:20px">' +
        '<div class="card-header">' +
            '<div class="card-title">负荷需求</div>' +
            '<span class="text-mono" style="font-size:18px;font-weight:700;color:var(--accent)" id="ps-demand-value">' + demand + ' MW</span>' +
        '</div>' +
        '<div style="margin-top:8px">' +
            '<input type="range" id="ps-demand-slider" min="500" max="1800" step="10" value="' + demand + '" style="width:100%;accent-color:var(--accent);cursor:pointer" />' +
            '<div style="display:flex;justify-content:space-between;font-size:11px;color:var(--text-muted);margin-top:4px">' +
                '<span>500 MW</span><span>1800 MW</span>' +
            '</div>' +
        '</div>' +
        '<div style="margin-top:12px;text-align:right">' +
            '<button class="header-btn" id="ps-optimize-btn" style="padding:8px 24px;font-size:14px;border-color:var(--accent);color:var(--accent)">优化调度</button>' +
        '</div>' +
    '</div>';
}

function buildTurbineAllocationCards(turbines) {
    var maxPower = 0;
    for (var i = 0; i < turbines.length; i++) {
        if (turbines[i].assigned_power > maxPower) maxPower = turbines[i].assigned_power;
    }
    maxPower = maxPower || 350;

    var cards = '';
    for (var j = 0; j < turbines.length; j++) {
        var t = turbines[j];
        var pct = (t.assigned_power / maxPower) * 100;
        var barClass = riskBarClass(t.predicted_cavitation_risk);
        var badgeClass = riskBadgeClass(t.predicted_cavitation_risk);
        var statusHTML = t.is_running
            ? '<span class="badge badge-info">运行中</span>'
            : '<span class="badge" style="background:rgba(85,102,136,0.15);color:var(--text-muted);border:1px solid rgba(85,102,136,0.3)">停机</span>';

        cards += '<div class="card" style="padding:16px">' +
            '<div class="card-header" style="margin-bottom:8px">' +
                '<div class="card-title">' + t.turbine_id + '号机组</div>' +
                statusHTML +
            '</div>' +
            '<div style="display:flex;justify-content:space-between;font-size:12px;color:var(--text-secondary);margin-bottom:4px">' +
                '<span>分配功率</span>' +
                '<span class="text-mono">' + (t.is_running ? t.assigned_power.toFixed(1) : '0') + ' MW</span>' +
            '</div>' +
            '<div class="progress-bar" style="height:8px">' +
                '<div class="progress-bar-fill ' + barClass + '" style="width:' + (t.is_running ? pct : 0) + '%"></div>' +
            '</div>' +
            '<div style="display:flex;justify-content:space-between;align-items:center;margin-top:8px;font-size:11px">' +
                '<span style="color:var(--text-muted)">空化风险</span>' +
                '<span class="badge ' + badgeClass + '">' + riskLabel(t.predicted_cavitation_risk) + ' ' + (t.predicted_cavitation_risk * 100).toFixed(0) + '%</span>' +
            '</div>' +
            '<div style="display:flex;justify-content:space-between;font-size:11px;color:var(--text-muted);margin-top:6px">' +
                '<span>效率</span>' +
                '<span class="text-mono">' + (t.efficiency * 100).toFixed(1) + '%</span>' +
            '</div>' +
        '</div>';
    }
    return cards;
}

function buildSummaryStats(schedule) {
    var running = 0;
    for (var i = 0; i < schedule.turbine_schedules.length; i++) {
        if (schedule.turbine_schedules[i].is_running) running++;
    }
    return '<div class="card" style="margin-bottom:20px">' +
        '<div class="card-header"><div class="card-title">调度摘要</div></div>' +
        '<div style="display:grid;grid-template-columns:repeat(3,1fr);gap:16px;margin-top:8px">' +
            '<div style="text-align:center">' +
                '<div style="font-size:28px;font-weight:700;color:var(--accent);font-family:var(--font-mono)">' + (schedule.total_efficiency * 100).toFixed(1) + '%</div>' +
                '<div style="font-size:12px;color:var(--text-muted);margin-top:4px">总效率</div>' +
            '</div>' +
            '<div style="text-align:center">' +
                '<div style="font-size:28px;font-weight:700;color:var(--cav-incipient);font-family:var(--font-mono)">' + (schedule.total_cavitation_risk * 100).toFixed(1) + '%</div>' +
                '<div style="font-size:12px;color:var(--text-muted);margin-top:4px">总空化风险</div>' +
            '</div>' +
            '<div style="text-align:center">' +
                '<div style="font-size:28px;font-weight:700;color:var(--cav-none);font-family:var(--font-mono)">' + running + '</div>' +
                '<div style="font-size:12px;color:var(--text-muted);margin-top:4px">运行机组</div>' +
            '</div>' +
        '</div>' +
    '</div>';
}

function drawComparisonChart(canvas, turbines) {
    var dpr = window.devicePixelRatio || 1;
    var w = 700, h = 250;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    canvas.style.width = w + 'px';
    canvas.style.height = h + 'px';
    var ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg-primary').trim() || '#0B1426';
    ctx.fillRect(0, 0, w, h);

    var margin = { top: 30, right: 30, bottom: 40, left: 60 };
    var plotW = w - margin.left - margin.right;
    var plotH = h - margin.top - margin.bottom;
    var n = turbines.length;
    var groupW = plotW / n;
    var barW = groupW * 0.3;
    var gap = groupW * 0.1;

    ctx.strokeStyle = '#1E3A5F';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(margin.left, margin.top);
    ctx.lineTo(margin.left, margin.top + plotH);
    ctx.lineTo(margin.left + plotW, margin.top + plotH);
    ctx.stroke();

    var maxPower = 0;
    for (var i = 0; i < n; i++) {
        if (turbines[i].assigned_power > maxPower) maxPower = turbines[i].assigned_power;
    }
    maxPower = maxPower || 350;

    ctx.font = '10px "JetBrains Mono", monospace';
    ctx.fillStyle = '#556688';
    ctx.textAlign = 'right';
    for (var v = 0; v <= 5; v++) {
        var vy = margin.top + plotH - (v / 5) * plotH;
        ctx.fillText(Math.round(v / 5 * maxPower) + '', margin.left - 8, vy + 3);
        ctx.strokeStyle = 'rgba(30,58,95,0.3)';
        ctx.beginPath();
        ctx.moveTo(margin.left, vy);
        ctx.lineTo(margin.left + plotW, vy);
        ctx.stroke();
    }

    for (var j = 0; j < n; j++) {
        var t = turbines[j];
        var cx = margin.left + groupW * j + groupW / 2;

        var powerH = (t.assigned_power / maxPower) * plotH;
        var powerX = cx - barW - gap / 2;
        var powerGrad = ctx.createLinearGradient(0, margin.top + plotH - powerH, 0, margin.top + plotH);
        powerGrad.addColorStop(0, '#00D4FF');
        powerGrad.addColorStop(1, '#006688');
        ctx.fillStyle = powerGrad;
        ctx.fillRect(powerX, margin.top + plotH - powerH, barW, powerH);

        var riskH = t.predicted_cavitation_risk * plotH;
        var riskX = cx + gap / 2;
        var riskGrad = ctx.createLinearGradient(0, margin.top + plotH - riskH, 0, margin.top + plotH);
        riskGrad.addColorStop(0, '#F39C12');
        riskGrad.addColorStop(1, '#8B5A00');
        ctx.fillStyle = riskGrad;
        ctx.fillRect(riskX, margin.top + plotH - riskH, barW, riskH);

        ctx.font = '11px "Noto Sans SC", sans-serif';
        ctx.fillStyle = '#8899B4';
        ctx.textAlign = 'center';
        ctx.fillText(t.turbine_id + '号', cx, margin.top + plotH + 18);
    }

    ctx.font = '11px "Noto Sans SC", sans-serif';
    var lx = margin.left + plotW - 120, ly = margin.top + 10;
    ctx.fillStyle = '#00D4FF';
    ctx.fillRect(lx, ly, 12, 8);
    ctx.fillStyle = '#8899B4';
    ctx.textAlign = 'left';
    ctx.fillText('分配功率', lx + 18, ly + 8);

    ctx.fillStyle = '#F39C12';
    ctx.fillRect(lx, ly + 18, 12, 8);
    ctx.fillStyle = '#8899B4';
    ctx.fillText('空化风险', lx + 18, ly + 26);
}

export function renderPlantSchedulerPanel(container, schedule, onOptimize) {
    if (!schedule) return;

    var turbines = schedule.turbine_schedules || [];

    container.innerHTML =
        '<div class="card" style="margin-bottom:20px">' +
            '<div class="card-header">' +
                '<div>' +
                    '<div class="card-title">电站优化调度</div>' +
                    '<div class="card-subtitle">基于空化风险约束的负荷优化分配</div>' +
                '</div>' +
            '</div>' +
        '</div>' +
        buildDemandControl(schedule.total_demand_mw) +
        buildSummaryStats(schedule) +
        '<div class="grid-3" style="gap:16px;margin-bottom:20px">' + buildTurbineAllocationCards(turbines) + '</div>' +
        '<div class="card" style="padding:12px">' +
            '<div class="card-header" style="margin-bottom:8px"><div class="card-title">功率/风险对比</div></div>' +
            '<div class="canvas-container" style="aspect-ratio:28/10">' +
                '<canvas id="ps-comparison-canvas"></canvas>' +
            '</div>' +
        '</div>';

    var slider = document.getElementById('ps-demand-slider');
    var valueDisplay = document.getElementById('ps-demand-value');
    if (slider && valueDisplay) {
        slider.addEventListener('input', function () {
            valueDisplay.textContent = slider.value + ' MW';
        });
    }

    var optBtn = document.getElementById('ps-optimize-btn');
    if (optBtn && onOptimize) {
        optBtn.addEventListener('click', function () {
            var demandVal = slider ? parseInt(slider.value, 10) : schedule.total_demand_mw;
            onOptimize(demandVal);
        });
    }

    var compCanvas = document.getElementById('ps-comparison-canvas');
    if (compCanvas) {
        drawComparisonChart(compCanvas, turbines);
    }
}
