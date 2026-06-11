export function physicalTypeLabel(type) {
    var labels = { 1: '云空化', 2: '片空化', 3: '超空化', 4: '未知' };
    return labels[type] || '未知';
}

export function physicalTypeColor(type) {
    var colors = { 1: '#3498DB', 2: '#E67E22', 3: '#E74C3C', 4: '#95A5A6' };
    return colors[type] || '#95A5A6';
}

function formatTimestamp(ms) {
    var d = new Date(ms);
    return d.getFullYear() + '-' +
        String(d.getMonth() + 1).padStart(2, '0') + '-' +
        String(d.getDate()).padStart(2, '0') + ' ' +
        String(d.getHours()).padStart(2, '0') + ':' +
        String(d.getMinutes()).padStart(2, '0') + ':' +
        String(d.getSeconds()).padStart(2, '0');
}

function buildLibraryTable(signatures) {
    var rows = '';
    for (var i = 0; i < signatures.length; i++) {
        var s = signatures[i];
        var col = physicalTypeColor(s.physical_type);
        rows += '<tr>' +
            '<td class="text-mono">' + s.id + '</td>' +
            '<td><span style="color:' + col + '">' + physicalTypeLabel(s.physical_type) + '</span></td>' +
            '<td class="text-mono">' + (s.label || '-') + '</td>' +
            '<td class="text-mono">' + (s.confidence != null ? (s.confidence * 100).toFixed(1) + '%' : '-') + '</td>' +
            '<td class="text-mono">' + formatTimestamp(s.timestamp_ms) + '</td>' +
        '</tr>';
    }
    return '<div class="card" style="padding:12px">' +
        '<div class="card-header" style="margin-bottom:8px"><div class="card-title">声纹库</div></div>' +
        '<div style="max-height:240px;overflow-y:auto">' +
            '<table class="data-table">' +
                '<thead><tr><th>ID</th><th>类型</th><th>标签</th><th>置信度</th><th>时间</th></tr></thead>' +
                '<tbody>' + rows + '</tbody>' +
            '</table>' +
        '</div>' +
    '</div>';
}

function computePCA2D(features, centroids) {
    var allVecs = [];
    for (var i = 0; i < features.length; i++) {
        allVecs.push(features[i]);
    }
    for (var c = 0; c < centroids.length; c++) {
        allVecs.push(centroids[c]);
    }
    if (allVecs.length === 0) return { points: [], centroidPoints: [] };

    var dim = allVecs[0].length;
    var mean = [];
    for (var d = 0; d < dim; d++) {
        var sum = 0;
        for (var v = 0; v < allVecs.length; v++) {
            sum += allVecs[v][d];
        }
        mean.push(sum / allVecs.length);
    }

    var maxRange = 0;
    for (var r = 0; r < dim; r++) {
        var rangeVal = 0;
        for (var rv = 0; rv < allVecs.length; rv++) {
            var diff = Math.abs(allVecs[rv][r] - mean[r]);
            if (diff > rangeVal) rangeVal = diff;
        }
        if (rangeVal > maxRange) maxRange = rangeVal;
    }

    var points = [];
    for (var p = 0; p < features.length; p++) {
        var px = 0, py = 0;
        if (dim >= 2) {
            px = (features[p][0] - mean[0]) / (maxRange || 1);
            py = (features[p][1] - mean[1]) / (maxRange || 1);
        } else if (dim === 1) {
            px = (features[p][0] - mean[0]) / (maxRange || 1);
            py = 0;
        }
        points.push({ x: px, y: py });
    }

    var centroidPoints = [];
    for (var ce = 0; ce < centroids.length; ce++) {
        var cpx = 0, cpy = 0;
        if (dim >= 2) {
            cpx = (centroids[ce][0] - mean[0]) / (maxRange || 1);
            cpy = (centroids[ce][1] - mean[1]) / (maxRange || 1);
        } else if (dim === 1) {
            cpx = (centroids[ce][0] - mean[0]) / (maxRange || 1);
            cpy = 0;
        }
        centroidPoints.push({ x: cpx, y: cpy });
    }

    return { points: points, centroidPoints: centroidPoints };
}

function drawScatterPlot(canvas, signatures, centroids) {
    var dpr = window.devicePixelRatio || 1;
    var w = 400, h = 350;
    canvas.width = w * dpr;
    canvas.height = h * dpr;
    canvas.style.width = w + 'px';
    canvas.style.height = h + 'px';
    var ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg-primary').trim() || '#0B1426';
    ctx.fillRect(0, 0, w, h);

    var margin = { top: 20, right: 20, bottom: 40, left: 50 };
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
    ctx.fillText('PCA1', margin.left + plotW / 2, margin.top + plotH + 28);
    ctx.save();
    ctx.translate(12, margin.top + plotH / 2);
    ctx.rotate(-Math.PI / 2);
    ctx.fillText('PCA2', 0, 0);
    ctx.restore();

    var features = [];
    var types = [];
    for (var i = 0; i < signatures.length; i++) {
        features.push(signatures[i].spectral_features);
        types.push(signatures[i].physical_type);
    }

    var pca = computePCA2D(features, centroids);

    for (var j = 0; j < pca.points.length; j++) {
        var pt = pca.points[j];
        var col = physicalTypeColor(types[j]);
        var px = margin.left + (pt.x + 1) / 2 * plotW;
        var py = margin.top + (1 - (pt.y + 1) / 2) * plotH;

        ctx.beginPath();
        ctx.arc(px, py, 4, 0, Math.PI * 2);
        ctx.fillStyle = col;
        ctx.globalAlpha = 0.7;
        ctx.fill();
        ctx.globalAlpha = 1;
    }

    for (var k = 0; k < pca.centroidPoints.length; k++) {
        var cpt = pca.centroidPoints[k];
        var ccol = physicalTypeColor(k + 1);
        var cpx = margin.left + (cpt.x + 1) / 2 * plotW;
        var cpy = margin.top + (1 - (cpt.y + 1) / 2) * plotH;

        ctx.beginPath();
        ctx.arc(cpx, cpy, 8, 0, Math.PI * 2);
        ctx.fillStyle = ccol;
        ctx.globalAlpha = 0.3;
        ctx.fill();
        ctx.globalAlpha = 1;

        ctx.beginPath();
        ctx.arc(cpx, cpy, 8, 0, Math.PI * 2);
        ctx.strokeStyle = ccol;
        ctx.lineWidth = 2;
        ctx.stroke();

        ctx.font = '10px "Noto Sans SC", sans-serif';
        ctx.fillStyle = ccol;
        ctx.textAlign = 'center';
        ctx.fillText(physicalTypeLabel(k + 1), cpx, cpy - 14);
    }
}

function buildClassifySection() {
    return '<div class="card" style="padding:16px">' +
        '<div class="card-header" style="margin-bottom:12px"><div class="card-title">声纹分类</div></div>' +
        '<div style="margin-bottom:12px">' +
            '<label style="font-size:12px;color:var(--text-muted);display:block;margin-bottom:4px">频谱特征 (逗号分隔)</label>' +
            '<input type="text" id="as-classify-input" placeholder="0.12,0.45,0.78,..." style="width:100%;padding:8px 12px;background:var(--bg-primary);border:1px solid var(--border);border-radius:var(--radius-md);color:var(--text-primary);font-family:var(--font-mono);font-size:12px;outline:none" />' +
        '</div>' +
        '<button class="header-btn" id="as-classify-btn" style="border-color:var(--accent);color:var(--accent);padding:8px 20px">分类识别</button>' +
        '<div id="as-classify-result" style="margin-top:12px"></div>' +
    '</div>';
}

function drawPieChart(canvas, signatures) {
    var dpr = window.devicePixelRatio || 1;
    var size = 240;
    canvas.width = size * dpr;
    canvas.height = size * dpr;
    canvas.style.width = size + 'px';
    canvas.style.height = size + 'px';
    var ctx = canvas.getContext('2d');
    ctx.scale(dpr, dpr);

    ctx.fillStyle = getComputedStyle(document.documentElement).getPropertyValue('--bg-primary').trim() || '#0B1426';
    ctx.fillRect(0, 0, size, size);

    var counts = {};
    for (var i = 0; i < signatures.length; i++) {
        var t = signatures[i].physical_type;
        counts[t] = (counts[t] || 0) + 1;
    }

    var total = signatures.length;
    if (total === 0) return;

    var cx = size / 2, cy = size / 2, r = 80;
    var startAngle = -Math.PI / 2;
    var typeKeys = [];
    for (var key in counts) {
        if (counts.hasOwnProperty(key)) {
            typeKeys.push(parseInt(key, 10));
        }
    }
    typeKeys.sort(function(a, b) { return a - b; });

    for (var j = 0; j < typeKeys.length; j++) {
        var typeKey = typeKeys[j];
        var sliceAngle = (counts[typeKey] / total) * 2 * Math.PI;
        var endAngle = startAngle + sliceAngle;
        var col = physicalTypeColor(typeKey);

        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.arc(cx, cy, r, startAngle, endAngle);
        ctx.closePath();
        ctx.fillStyle = col;
        ctx.fill();

        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.arc(cx, cy, r, startAngle, endAngle);
        ctx.closePath();
        ctx.strokeStyle = 'rgba(11,20,38,0.5)';
        ctx.lineWidth = 2;
        ctx.stroke();

        if (sliceAngle > 0.2) {
            var midAngle = startAngle + sliceAngle / 2;
            var labelR = r * 0.6;
            var lx = cx + Math.cos(midAngle) * labelR;
            var ly = cy + Math.sin(midAngle) * labelR;
            ctx.font = '11px "Noto Sans SC", sans-serif';
            ctx.fillStyle = '#ffffff';
            ctx.textAlign = 'center';
            ctx.fillText(physicalTypeLabel(typeKey), lx, ly - 4);
            ctx.font = '10px "JetBrains Mono", monospace';
            ctx.fillText(Math.round(counts[typeKey] / total * 100) + '%', lx, ly + 10);
        }

        startAngle = endAngle;
    }

    var legendX = 10, legendY = size - 20;
    ctx.font = '10px "Noto Sans SC", sans-serif';
    ctx.textAlign = 'left';
    var legendItems = typeKeys;
    for (var lk = 0; lk < legendItems.length; lk++) {
        var lcol = physicalTypeColor(legendItems[lk]);
        ctx.fillStyle = lcol;
        ctx.fillRect(legendX + lk * 70, legendY, 8, 8);
        ctx.fillStyle = '#8899B4';
        ctx.fillText(physicalTypeLabel(legendItems[lk]), legendX + lk * 70 + 12, legendY + 8);
    }
}

function setupClassify(centroids) {
    var btn = document.getElementById('as-classify-btn');
    var input = document.getElementById('as-classify-input');
    var resultDiv = document.getElementById('as-classify-result');
    if (!btn || !input || !resultDiv) return;

    btn.addEventListener('click', function () {
        var raw = input.value.trim();
        if (!raw) {
            resultDiv.innerHTML = '<span style="color:var(--text-muted)">请输入特征向量</span>';
            return;
        }
        var parts = raw.split(',');
        var features = [];
        for (var i = 0; i < parts.length; i++) {
            var val = parseFloat(parts[i].trim());
            if (!isNaN(val)) features.push(val);
        }
        if (features.length === 0) {
            resultDiv.innerHTML = '<span style="color:var(--cav-critical)">无法解析特征</span>';
            return;
        }

        var minDist = Infinity;
        var bestType = 4;
        for (var c = 0; c < centroids.length; c++) {
            var dist = 0;
            var cdim = Math.min(features.length, centroids[c].length);
            for (var d = 0; d < cdim; d++) {
                var diff = features[d] - centroids[c][d];
                dist += diff * diff;
            }
            if (dist < minDist) {
                minDist = dist;
                bestType = c + 1;
            }
        }

        var conf = Math.max(0, 1 - Math.sqrt(minDist) / 10);
        var col = physicalTypeColor(bestType);

        resultDiv.innerHTML =
            '<div style="padding:12px;background:var(--bg-primary);border-radius:var(--radius-md);border:1px solid var(--border)">' +
                '<div style="font-size:12px;color:var(--text-muted);margin-bottom:6px">分类结果</div>' +
                '<div style="font-size:18px;font-weight:700;color:' + col + '">' + physicalTypeLabel(bestType) + '</div>' +
                '<div style="font-size:12px;color:var(--text-secondary);margin-top:4px">置信度: <span class="text-mono">' + (conf * 100).toFixed(1) + '%</span></div>' +
            '</div>';
    });
}

export function renderAcousticFingerprintPanel(container, signatures, centroids, gpuEnabled, daeTrained) {
    if (!signatures) return;
    centroids = centroids || [];

    var gpuColor = gpuEnabled ? '#2ECC71' : '#E74C3C';
    var gpuText = gpuEnabled ? '已启用' : '未启用';
    var daeColor = daeTrained ? '#2ECC71' : '#E74C3C';
    var daeText = daeTrained ? '已训练' : '未训练';

    container.innerHTML =
        '<div class="card" style="margin-bottom:20px">' +
            '<div class="card-header">' +
                '<div>' +
                    '<div class="card-title">声纹特征库与分类</div>' +
                    '<div class="card-subtitle">空化声纹识别 · ' + signatures.length + ' 条记录</div>' +
                '</div>' +
                '<div style="display:flex;gap:16px;align-items:center">' +
                    '<span style="font-size:12px;color:var(--text-secondary)">GPU 加速: <span style="color:' + gpuColor + ';font-weight:600">' + gpuText + '</span></span>' +
                    '<span style="font-size:12px;color:var(--text-secondary)">降噪自编码器: <span style="color:' + daeColor + ';font-weight:600">' + daeText + '</span></span>' +
                '</div>' +
            '</div>' +
        '</div>' +
        '<div style="display:grid;grid-template-columns:1fr 1fr;gap:20px;margin-bottom:20px">' +
            buildLibraryTable(signatures) +
            '<div class="card" style="padding:12px">' +
                '<div class="card-header" style="margin-bottom:8px"><div class="card-title">PCA 聚类散点</div></div>' +
                '<div class="canvas-container" style="aspect-ratio:1/1">' +
                    '<canvas id="as-scatter-canvas"></canvas>' +
                '</div>' +
            '</div>' +
        '</div>' +
        '<div style="display:grid;grid-template-columns:1fr 1fr;gap:20px">' +
            buildClassifySection() +
            '<div class="card" style="padding:12px">' +
                '<div class="card-header" style="margin-bottom:8px"><div class="card-title">类型分布</div></div>' +
                '<div class="canvas-container" style="aspect-ratio:1/1">' +
                    '<canvas id="as-pie-canvas"></canvas>' +
                '</div>' +
            '</div>' +
        '</div>';

    var scatterCanvas = document.getElementById('as-scatter-canvas');
    if (scatterCanvas) {
        drawScatterPlot(scatterCanvas, signatures, centroids);
    }

    var pieCanvas = document.getElementById('as-pie-canvas');
    if (pieCanvas) {
        drawPieChart(pieCanvas, signatures);
    }

    setupClassify(centroids);
}
