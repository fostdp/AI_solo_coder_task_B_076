var _robotAnimFrame = null;
var _robotAnimProgress = 0;
var _robotAnimWaypoints = [];
var _robotAnimSpeed = 0.004;

function actionColor(action) {
    if (action === 'inspect') return '#00D4FF';
    if (action === 'grind') return '#F39C12';
    if (action === 'weld') return '#E74C3C';
    return '#95A5A6';
}

function actionLabel(action) {
    if (action === 'inspect') return '检测';
    if (action === 'grind') return '打磨';
    if (action === 'weld') return '焊接';
    return '未知';
}

function isoProject(x, y, z) {
    var isoX = (x - y) * 0.866;
    var isoY = (x + y) * 0.5 - z;
    return { x: isoX, y: isoY };
}

function drawBladeSurface(ctx, w, h) {
    var cx = w / 2, cy = h / 2;
    var bladeW = 280, bladeH = 180;

    var tl = isoProject(-bladeW / 2, -bladeH / 2, 40);
    var tr = isoProject(bladeW / 2, -bladeH / 2, 40);
    var br = isoProject(bladeW / 2, bladeH / 2, 0);
    var bl = isoProject(-bladeW / 2, bladeH / 2, 0);

    ctx.save();
    ctx.translate(cx, cy);

    ctx.beginPath();
    ctx.moveTo(tl.x, tl.y);
    ctx.lineTo(tr.x, tr.y);
    ctx.lineTo(br.x, br.y);
    ctx.lineTo(bl.x, bl.y);
    ctx.closePath();
    ctx.fillStyle = 'rgba(22,32,64,0.8)';
    ctx.fill();
    ctx.strokeStyle = 'var(--border)';
    ctx.lineWidth = 1;
    ctx.stroke();

    ctx.strokeStyle = 'rgba(30,58,95,0.4)';
    ctx.lineWidth = 0.5;
    for (var i = 1; i < 6; i++) {
        var frac = i / 6;
        var left = { x: tl.x + (bl.x - tl.x) * frac, y: tl.y + (bl.y - tl.y) * frac };
        var right = { x: tr.x + (br.x - tr.x) * frac, y: tr.y + (br.y - tr.y) * frac };
        ctx.beginPath();
        ctx.moveTo(left.x, left.y);
        ctx.lineTo(right.x, right.y);
        ctx.stroke();
    }
    for (var j = 1; j < 8; j++) {
        var frac2 = j / 8;
        var top = { x: tl.x + (tr.x - tl.x) * frac2, y: tl.y + (tr.y - tl.y) * frac2 };
        var bottom = { x: bl.x + (br.x - bl.x) * frac2, y: bl.y + (br.y - bl.y) * frac2 };
        ctx.beginPath();
        ctx.moveTo(top.x, top.y);
        ctx.lineTo(bottom.x, bottom.y);
        ctx.stroke();
    }

    ctx.restore();

    return { cx: cx, cy: cy, bladeW: bladeW, bladeH: bladeH, tl: tl, tr: tr, br: br, bl: bl };
}

function waypointToCanvas(wp, surface) {
    var nx = (wp.x || 0) / 100;
    var ny = (wp.y || 0) / 100;
    var topX = surface.tl.x + (surface.tr.x - surface.tl.x) * nx;
    var topY = surface.tl.y + (surface.tr.y - surface.tl.y) * nx;
    var botX = surface.bl.x + (surface.br.x - surface.bl.x) * nx;
    var botY = surface.bl.y + (surface.br.y - surface.bl.y) * nx;
    var px = topX + (botX - topX) * ny;
    var py = topY + (botY - topY) * ny;
    return { x: surface.cx + px, y: surface.cy + py };
}

function drawWaypoints(ctx, waypoints, surface, robotIdx) {
    if (!waypoints || waypoints.length === 0) return;

    var points = [];
    for (var i = 0; i < waypoints.length; i++) {
        points.push(waypointToCanvas(waypoints[i], surface));
    }

    ctx.beginPath();
    ctx.strokeStyle = 'rgba(0,212,255,0.3)';
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 4]);
    for (var j = 0; j < points.length; j++) {
        if (j === 0) ctx.moveTo(points[j].x, points[j].y);
        else ctx.lineTo(points[j].x, points[j].y);
    }
    ctx.stroke();
    ctx.setLineDash([]);

    for (var k = 0; k < waypoints.length; k++) {
        var col = actionColor(waypoints[k].action);
        var pt = points[k];

        ctx.beginPath();
        ctx.arc(pt.x, pt.y, 5, 0, Math.PI * 2);
        ctx.fillStyle = col;
        ctx.fill();
        ctx.strokeStyle = 'rgba(0,0,0,0.5)';
        ctx.lineWidth = 1;
        ctx.stroke();

        ctx.font = '9px "Noto Sans SC", sans-serif';
        ctx.fillStyle = '#8899B4';
        ctx.textAlign = 'center';
        ctx.fillText(actionLabel(waypoints[k].action), pt.x, pt.y - 10);
    }

    if (robotIdx >= 0 && robotIdx < points.length) {
        var rp = points[robotIdx];
        ctx.beginPath();
        ctx.arc(rp.x, rp.y, 8, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(0,212,255,0.3)';
        ctx.fill();
        ctx.beginPath();
        ctx.arc(rp.x, rp.y, 4, 0, Math.PI * 2);
        ctx.fillStyle = '#00D4FF';
        ctx.fill();
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.5;
        ctx.stroke();
    }
}

function drawIsometricView(canvas, plans, robotIdx) {
    var dpr = window.devicePixelRatio || 1;
    var rect = canvas.parentElement.getBoundingClientRect();
    var w = rect.width || 600;
    var h = rect.height || 400;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    canvas.style.width = w + 'px';
    canvas.style.height = h + 'px';
    var ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg-primary').trim() || '#0B1426';
    ctx.fillRect(0, 0, w, h);

    var surface = drawBladeSurface(ctx, w, h);

    var firstPlan = plans && plans.length > 0 ? plans[0] : null;
    if (firstPlan && firstPlan.waypoints) {
        drawWaypoints(ctx, firstPlan.waypoints, surface, robotIdx);
    }

    var legendX = 20, legendY = 20;
    var actions = [
        { action: 'inspect', label: '检测' },
        { action: 'grind', label: '打磨' },
        { action: 'weld', label: '焊接' }
    ];
    for (var li = 0; li < actions.length; li++) {
        var lc = actionColor(actions[li].action);
        ctx.beginPath();
        ctx.arc(legendX + 6, legendY + li * 20 + 6, 5, 0, Math.PI * 2);
        ctx.fillStyle = lc;
        ctx.fill();
        ctx.font = '12px "Noto Sans SC", sans-serif';
        ctx.fillStyle = '#8899B4';
        ctx.textAlign = 'left';
        ctx.fillText(actions[li].label, legendX + 16, legendY + li * 20 + 10);
    }
}

function buildSummaryTable(plans) {
    var rows = '';
    for (var p = 0; p < plans.length; p++) {
        var plan = plans[p];
        var wps = plan.waypoints || [];
        for (var w = 0; w < wps.length; w++) {
            var wp = wps[w];
            rows += '<tr>' +
                '<td class="text-mono">' + plan.turbine_id + '号机组</td>' +
                '<td class="text-mono">' + (wp.blade || '-') + '</td>' +
                '<td class="text-mono">' + (wp.zone || '-') + '</td>' +
                '<td><span style="color:' + actionColor(wp.action) + '">' + actionLabel(wp.action) + '</span></td>' +
                '<td class="text-mono">' + (wp.duration_s ? wp.duration_s.toFixed(1) + 's' : '-') + '</td>' +
                '<td class="text-mono">' + (wp.depth_mm ? wp.depth_mm.toFixed(2) + 'mm' : '-') + '</td>' +
            '</tr>';
        }
    }
    return '<table class="data-table">' +
        '<thead><tr><th>机组</th><th>叶片</th><th>区域</th><th>动作</th><th>时长</th><th>深度</th></tr></thead>' +
        '<tbody>' + rows + '</tbody>' +
    '</table>';
}

function buildPlanCards(plans) {
    var cards = '';
    for (var i = 0; i < plans.length; i++) {
        var p = plans[i];
        var wpCount = p.waypoints ? p.waypoints.length : 0;
        cards += '<div class="card" style="padding:14px">' +
            '<div class="card-header" style="margin-bottom:8px">' +
                '<div class="card-title">' + p.turbine_id + '号机组路径</div>' +
                '<span class="badge badge-info">' + wpCount + ' 航点</span>' +
            '</div>' +
            '<div style="display:flex;gap:16px;font-size:12px;color:var(--text-secondary)">' +
                '<span>预计: <span class="text-mono">' + (p.estimated_duration_h ? p.estimated_duration_h.toFixed(1) : '-') + 'h</span></span>' +
                '<span>优先级: <span class="text-mono">' + (p.priority || '-') + '</span></span>' +
            '</div>' +
        '</div>';
    }
    return cards;
}

export function renderRobotPlannerPanel(container, plans, driftCorrectionActive, currentSpeed) {
    if (!plans || plans.length === 0) return;

    var driftStatusText = driftCorrectionActive ? '活跃' : '未激活';
    var driftStatusColor = driftCorrectionActive ? '#00D4FF' : '#95A5A6';
    var currentSpeedText = (typeof currentSpeed === 'number') ? currentSpeed.toFixed(1) : '-';

    container.innerHTML =
        '<div class="card" style="margin-bottom:20px">' +
            '<div class="card-header">' +
                '<div>' +
                    '<div class="card-title">机器人路径规划</div>' +
                    '<div class="card-subtitle">等轴测视图 · 路径与航点</div>' +
                '</div>' +
            '</div>' +
            '<div style="display:flex;gap:20px;font-size:12px;color:var(--text-secondary);margin-top:8px">' +
                '<span>漂移修正: <span style="color:' + driftStatusColor + '">' + driftStatusText + '</span></span>' +
                '<span>水流速度: <span class="text-mono">' + currentSpeedText + ' m/s</span></span>' +
            '</div>' +
        '</div>' +
        '<div class="card" style="margin-bottom:20px;padding:12px">' +
            '<div class="card-header" style="margin-bottom:8px"><div class="card-title">路径视图</div></div>' +
            '<div class="canvas-container" style="aspect-ratio:3/2">' +
                '<canvas id="robot-path-canvas"></canvas>' +
            '</div>' +
        '</div>' +
        '<div class="grid-3" style="gap:16px;margin-bottom:20px">' + buildPlanCards(plans) + '</div>' +
        '<div class="card" style="padding:12px">' +
            '<div class="card-header" style="margin-bottom:8px"><div class="card-title">路径详情</div></div>' +
            buildSummaryTable(plans) +
        '</div>';

    var canvas = document.getElementById('robot-path-canvas');
    if (canvas) {
        drawIsometricView(canvas, plans, -1);
    }
}

export function startRobotPlannerAnimation(canvas, waypoints) {
    stopRobotPlannerAnimation();
    _robotAnimWaypoints = waypoints || [];
    _robotAnimProgress = 0;

    function animate() {
        _robotAnimProgress += _robotAnimSpeed;
        if (_robotAnimProgress >= 1) _robotAnimProgress = 0;

        var idx = Math.floor(_robotAnimProgress * _robotAnimWaypoints.length);
        if (idx >= _robotAnimWaypoints.length) idx = _robotAnimWaypoints.length - 1;

        drawIsometricView(canvas, [{ turbine_id: 1, waypoints: _robotAnimWaypoints }], idx);
        _robotAnimFrame = requestAnimationFrame(animate);
    }

    _robotAnimFrame = requestAnimationFrame(animate);
}

export function stopRobotPlannerAnimation() {
    if (_robotAnimFrame) {
        cancelAnimationFrame(_robotAnimFrame);
        _robotAnimFrame = null;
    }
    _robotAnimProgress = 0;
    _robotAnimWaypoints = [];
}
