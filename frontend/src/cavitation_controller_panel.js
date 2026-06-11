var _cavitationControllerHistory = [];
var _cavitationControllerMaxHistory = 60;

function cavitationBarClass(cavitation) {
    if (cavitation < 0.3) return 'green';
    if (cavitation < 0.6) return 'yellow';
    return 'red';
}

function cavitationBadgeClass(cavitation) {
    if (cavitation < 0.15) return 'badge-none';
    if (cavitation < 0.45) return 'badge-incipient';
    if (cavitation < 0.75) return 'badge-critical';
    return 'badge-developed';
}

function cavitationLabel(cavitation) {
    if (cavitation < 0.15) return '无';
    if (cavitation < 0.45) return '初生';
    if (cavitation < 0.75) return '临界';
    return '发展';
}

function describeArc(cx, cy, r, startAngle, endAngle) {
    var start = polarToCartesian(cx, cy, r, endAngle);
    var end = polarToCartesian(cx, cy, r, startAngle);
    var largeArcFlag = endAngle - startAngle <= 180 ? '0' : '1';
    return 'M ' + start.x + ' ' + start.y + ' A ' + r + ' ' + r + ' 0 ' + largeArcFlag + ' 0 ' + end.x + ' ' + end.y;
}

function polarToCartesian(cx, cy, r, angleDeg) {
    var angleRad = (angleDeg - 90) * Math.PI / 180;
    return { x: cx + r * Math.cos(angleRad), y: cy + r * Math.sin(angleRad) };
}

function buildArcSvg(currentPct, targetPct) {
    var cx = 50, cy = 50, r = 38;
    var bgPath = describeArc(cx, cy, r, 0, 270);
    var currentEnd = 270 * (currentPct / 100);
    var currentPath = currentPct > 0 ? describeArc(cx, cy, r, 0, currentEnd) : '';
    var targetEnd = 270 * (targetPct / 100);
    var targetPath = targetPct > 0 ? describeArc(cx, cy, r, 0, targetEnd) : '';
    return '<svg viewBox="0 0 100 100" width="90" height="90">' +
        '<circle cx="' + cx + '" cy="' + cy + '" r="' + r + '" fill="none" stroke="rgba(30,58,95,0.4)" stroke-width="6" stroke-dasharray="2 2" />' +
        (targetPath ? '<path d="' + targetPath + '" fill="none" stroke="rgba(0,212,255,0.25)" stroke-width="6" stroke-linecap="round" />' : '') +
        (currentPath ? '<path d="' + currentPath + '" fill="none" stroke="var(--accent)" stroke-width="6" stroke-linecap="round" />' : '') +
        '<text x="' + cx + '" y="' + (cy - 2) + '" text-anchor="middle" fill="var(--text-primary)" font-size="14" font-weight="700" font-family="var(--font-mono)">' + currentPct.toFixed(0) + '%</text>' +
        '<text x="' + cx + '" y="' + (cy + 12) + '" text-anchor="middle" fill="var(--text-muted)" font-size="8" font-family="var(--font-mono)">/' + targetPct.toFixed(0) + '%</text>' +
        '</svg>';
}

function buildPowerBars(cmd) {
    var maxPower = 350;
    var currentW = Math.min(100, (cmd.current_power / maxPower) * 100);
    var targetW = Math.min(100, (cmd.target_power / maxPower) * 100);
    return '<div style="margin-top:10px">' +
        '<div style="display:flex;justify-content:space-between;font-size:11px;color:var(--text-muted);margin-bottom:3px">' +
            '<span>功率</span>' +
            '<span class="text-mono">' + cmd.current_power.toFixed(1) + ' / ' + cmd.target_power.toFixed(1) + ' MW</span>' +
        '</div>' +
        '<div class="progress-bar" style="position:relative;height:8px">' +
            '<div class="progress-bar-fill" style="width:' + targetW + '%;background:rgba(0,212,255,0.2);position:absolute;top:0;left:0"></div>' +
            '<div class="progress-bar-fill cyan" style="width:' + currentW + '%;background:linear-gradient(90deg,#0088aa,#00D4FF);position:absolute;top:0;left:0"></div>' +
        '</div>' +
    '</div>';
}

function buildCavitationBar(cmd) {
    var pct = Math.min(100, cmd.current_cavitation * 100);
    var barClass = cavitationBarClass(cmd.current_cavitation);
    var badgeClass = cavitationBadgeClass(cmd.current_cavitation);
    var label = cavitationLabel(cmd.current_cavitation);
    return '<div style="margin-top:10px">' +
        '<div style="display:flex;justify-content:space-between;align-items:center;font-size:11px;margin-bottom:3px">' +
            '<span style="color:var(--text-muted)">空化强度</span>' +
            '<span class="badge ' + badgeClass + '">' + label + ' ' + (cmd.current_cavitation * 100).toFixed(0) + '%</span>' +
        '</div>' +
        '<div class="progress-bar" style="height:6px">' +
            '<div class="progress-bar-fill ' + barClass + '" style="width:' + pct + '%"></div>' +
        '</div>' +
    '</div>';
}

function buildActiveBadge(active) {
    if (active) {
        return '<span class="badge badge-info" style="animation:pulse-glow 2s ease-in-out infinite">MPC 激活</span>';
    }
    return '<span class="badge" style="background:rgba(85,102,136,0.15);color:var(--text-muted);border:1px solid rgba(85,102,136,0.3)">MPC 未激活</span>';
}

function buildTurbineCard(cmd) {
    return '<div class="card" style="padding:16px">' +
        '<div class="card-header" style="margin-bottom:8px">' +
            '<div>' +
                '<div class="card-title">' + cmd.turbine_id + '号机组</div>' +
            '</div>' +
            buildActiveBadge(cmd.active) +
        '</div>' +
        '<div style="display:flex;align-items:center;gap:16px">' +
            '<div style="flex-shrink:0">' + buildArcSvg(cmd.current_opening, cmd.target_opening) + '</div>' +
            '<div style="flex:1;min-width:0">' +
                buildPowerBars(cmd) +
                buildCavitationBar(cmd) +
            '</div>' +
        '</div>' +
    '</div>';
}

function drawTimelineCanvas(canvas, history) {
    var dpr = window.devicePixelRatio || 1;
    var w = 800, h = 200;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    canvas.style.width = w + 'px';
    canvas.style.height = h + 'px';
    var ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg-primary').trim() || '#0B1426';
    ctx.fillRect(0, 0, w, h);

    var margin = { top: 20, right: 20, bottom: 30, left: 50 };
    var plotW = w - margin.left - margin.right;
    var plotH = h - margin.top - margin.bottom;

    ctx.strokeStyle = '#1E3A5F';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(margin.left, margin.top);
    ctx.lineTo(margin.left, margin.top + plotH);
    ctx.lineTo(margin.left + plotW, margin.top + plotH);
    ctx.stroke();

    ctx.font = '10px "JetBrains Mono", monospace';
    ctx.fillStyle = '#556688';
    ctx.textAlign = 'center';
    for (var i = 0; i <= 6; i++) {
        var x = margin.left + (i / 6) * plotW;
        ctx.fillText((i * 10) + '', x, margin.top + plotH + 16);
    }

    ctx.textAlign = 'right';
    for (var v = 0; v <= 4; v++) {
        var vy = margin.top + plotH - (v / 4) * plotH;
        ctx.fillText((v * 25) + '%', margin.left - 6, vy + 3);
        ctx.strokeStyle = 'rgba(30,58,95,0.3)';
        ctx.beginPath();
        ctx.moveTo(margin.left, vy);
        ctx.lineTo(margin.left + plotW, vy);
        ctx.stroke();
    }

    if (history.length === 0) return;

    var n = history.length;
    var stepX = plotW / Math.max(1, _cavitationControllerMaxHistory - 1);

    var openingColor = '#00D4FF';
    var powerColor = '#2ECC71';
    var cavitationColor = '#E74C3C';

    function drawLine(key, color, maxVal) {
        ctx.beginPath();
        ctx.strokeStyle = color;
        ctx.lineWidth = 1.5;
        for (var j = 0; j < n; j++) {
            var px = margin.left + ((_cavitationControllerMaxHistory - n + j) / (_cavitationControllerMaxHistory - 1)) * plotW;
            var val = history[j][key] / maxVal;
            var py = margin.top + plotH - val * plotH;
            if (j === 0) ctx.moveTo(px, py);
            else ctx.lineTo(px, py);
        }
        ctx.stroke();

        ctx.beginPath();
        ctx.fillStyle = color.replace(')', ',0.08)').replace('rgb', 'rgba').replace('#', '');
        var hexToRgba = function(hex, a) {
            var r = parseInt(hex.slice(1,3), 16);
            var g = parseInt(hex.slice(3,5), 16);
            var b = parseInt(hex.slice(5,7), 16);
            return 'rgba(' + r + ',' + g + ',' + b + ',' + a + ')';
        };
        ctx.fillStyle = hexToRgba(color, 0.08);
        for (var k = 0; k < n; k++) {
            var fx = margin.left + ((_cavitationControllerMaxHistory - n + k) / (_cavitationControllerMaxHistory - 1)) * plotW;
            var fval = history[k][key] / maxVal;
            var fy = margin.top + plotH - fval * plotH;
            if (k === 0) ctx.moveTo(fx, fy);
            else ctx.lineTo(fx, fy);
        }
        ctx.lineTo(margin.left + ((_cavitationControllerMaxHistory - 1) / (_cavitationControllerMaxHistory - 1)) * plotW, margin.top + plotH);
        ctx.lineTo(margin.left + ((_cavitationControllerMaxHistory - n) / (_cavitationControllerMaxHistory - 1)) * plotW, margin.top + plotH);
        ctx.closePath();
        ctx.fill();
    }

    drawLine('avg_opening', openingColor, 100);
    drawLine('avg_power', powerColor, 350);
    drawLine('avg_cavitation', cavitationColor, 1);

    ctx.font = '11px "Noto Sans SC", sans-serif';
    var legendX = margin.left + 10;
    var legendY = margin.top + 10;
    var legends = [
        { color: openingColor, label: '开度 (%)' },
        { color: powerColor, label: '功率 (MW/3.5)' },
        { color: cavitationColor, label: '空化' }
    ];
    for (var li = 0; li < legends.length; li++) {
        ctx.fillStyle = legends[li].color;
        ctx.fillRect(legendX, legendY + li * 16, 12, 3);
        ctx.fillStyle = '#8899B4';
        ctx.textAlign = 'left';
        ctx.fillText(legends[li].label, legendX + 16, legendY + li * 16 + 4);
    }
}

export function renderCavitationControllerPanel(container, commands, threadRunning, asyncEnabled) {
    if (!commands || commands.length === 0) return;

    var avgOpening = 0, avgPower = 0, avgCavitation = 0;
    for (var i = 0; i < commands.length; i++) {
        avgOpening += commands[i].current_opening;
        avgPower += commands[i].current_power;
        avgCavitation += commands[i].current_cavitation;
    }
    avgOpening = avgOpening / commands.length;
    avgPower = avgPower / commands.length;
    avgCavitation = avgCavitation / commands.length;

    _cavitationControllerHistory.push({
        avg_opening: avgOpening,
        avg_power: avgPower,
        avg_cavitation: avgCavitation
    });
    if (_cavitationControllerHistory.length > _cavitationControllerMaxHistory) {
        _cavitationControllerHistory.shift();
    }

    var cardsHTML = commands.map(function(cmd) {
        return buildTurbineCard(cmd);
    }).join('');

    var activeCount = 0;
    for (var a = 0; a < commands.length; a++) {
        if (commands[a].active) activeCount++;
    }

    var threadDotColor = threadRunning ? '#2ECC71' : '#E74C3C';
    var threadStatusText = threadRunning ? 'MPC 线程: 运行中' : 'MPC 线程: 已停止';
    var asyncToggleLabel = asyncEnabled ? '异步模式: 开' : '异步模式: 关';

    container.innerHTML =
        '<div class="card" style="margin-bottom:20px">' +
            '<div class="card-header">' +
                '<div>' +
                    '<div class="card-title">空化 MPC 控制面板</div>' +
                    '<div class="card-subtitle">模型预测控制 · ' + activeCount + '/' + commands.length + ' 机组激活</div>' +
                '</div>' +
                '<div style="display:flex;align-items:center;gap:14px">' +
                    '<span style="display:inline-flex;align-items:center;gap:6px;font-size:12px;color:var(--text-secondary)">' +
                        '<span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:' + threadDotColor + '"></span>' +
                        threadStatusText +
                    '</span>' +
                    '<button id="cc-async-toggle" style="font-size:11px;padding:4px 10px;border-radius:4px;border:1px solid rgba(85,102,136,0.3);background:rgba(85,102,136,0.15);color:var(--text-secondary);cursor:pointer">' +
                        asyncToggleLabel +
                    '</button>' +
                '</div>' +
            '</div>' +
        '</div>' +
        '<div class="grid-3" style="gap:16px">' + cardsHTML + '</div>' +
        '<div class="card" style="margin-top:20px;padding:16px">' +
            '<div class="card-header" style="margin-bottom:12px"><div class="card-title">趋势时间线</div></div>' +
            '<div class="canvas-container" style="aspect-ratio:4/1">' +
                '<canvas id="cc-timeline-canvas"></canvas>' +
            '</div>' +
        '</div>';

    var timelineCanvas = document.getElementById('cc-timeline-canvas');
    if (timelineCanvas) {
        drawTimelineCanvas(timelineCanvas, _cavitationControllerHistory);
    }
}
