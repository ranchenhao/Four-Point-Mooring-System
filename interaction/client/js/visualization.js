export class VesselVisualizer {
    constructor(canvasId) {
        this.canvas = document.getElementById(canvasId);
        this.ctx = this.canvas.getContext('2d');
        this.anchorPoints = [];
        this.vesselLength = 25;
        this.vesselWidth = 10;
        this.ropeAttachPoints = [
            [-this.vesselLength / 2, -this.vesselWidth / 2],
            [this.vesselLength / 2, -this.vesselWidth / 2],
            [-this.vesselLength / 2, this.vesselWidth / 2],
            [this.vesselLength / 2, this.vesselWidth / 2]
        ];

        this.targetTrajectory = [];
        this.currentTrajectory = [];
        this.maxTrajectoryPoints = 100;

        this.lastStateData = null;
        this._resizeTimer = null;

        this._sizeInitialized = false;

        this._initSize();
        this._drawEmpty();
        this._setupResizeHandler();

        if (!this._sizeInitialized) {
            this._retryInit();
        }
    }

    _retryInit() {
        requestAnimationFrame(() => {
            if (this._initSize()) {
                this._sizeInitialized = true;
                this._drawEmpty();
            } else {
                this._retryInit();
            }
        });
    }

    _initSize() {
        const container = this.canvas.parentElement;
        const w = container.clientWidth;
        const h = container.clientHeight;
        if (w > 0 && h > 0) {
            const dpr = window.devicePixelRatio || 1;
            const newW = Math.floor(w * dpr);
            const newH = Math.floor(h * dpr);
            if (this.canvas.width !== newW || this.canvas.height !== newH) {
                this.canvas.width = newW;
                this.canvas.height = newH;
                this.canvas.style.width = w + 'px';
                this.canvas.style.height = h + 'px';
                this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
            }
            this._sizeInitialized = true;
            return true;
        }
        return false;
    }

    _setupResizeHandler() {
        window.addEventListener('resize', () => {
            clearTimeout(this._resizeTimer);
            this._resizeTimer = setTimeout(() => {
                this._initSize();
                if (this.lastStateData) {
                    this._render();
                } else {
                    this._drawEmpty();
                }
            }, 200);
        });
    }

    _getViewBounds() {
        const vesselState = (this.lastStateData && this.lastStateData.vessel_state) || {};
        const vx = vesselState.x || 0;
        const vy = vesselState.y || 0;

        let allX = [vx];
        let allY = [vy];
        for (const a of this.anchorPoints) { allX.push(a[0]); allY.push(a[1]); }
        for (const p of this.targetTrajectory) { allX.push(p[0]); allY.push(p[1]); }
        for (const p of this.currentTrajectory) { allX.push(p[0]); allY.push(p[1]); }

        let minX = Math.min(...allX) - 20;
        let maxX = Math.max(...allX) + 20;
        let minY = Math.min(...allY) - 20;
        let maxY = Math.max(...allY) + 20;

        if (maxX - minX < 50) { minX -= 25; maxX += 25; }
        if (maxY - minY < 50) { minY -= 25; maxY += 25; }

        const container = this.canvas.parentElement;
        const w = container.clientWidth;
        const h = container.clientHeight;
        const scaleX = w / (maxX - minX);
        const scaleY = h / (maxY - minY);
        const scale = Math.min(scaleX, scaleY) * 0.9;

        return { minX, maxX, minY, maxY, scale, cx: (minX + maxX) / 2, cy: (minY + maxY) / 2, w, h };
    }

    _w2s(wx, wy, vb) {
        return [vb.w / 2 + (wx - vb.cx) * vb.scale, vb.h / 2 - (wy - vb.cy) * vb.scale];
    }

    _drawEmpty() {
        if (!this._initSize()) return;
        const container = this.canvas.parentElement;
        const w = container.clientWidth;
        const h = container.clientHeight;
        this.ctx.clearRect(0, 0, w, h);
        this.ctx.fillStyle = '#1a1a2e';
        this.ctx.fillRect(0, 0, w, h);
        this.ctx.fillStyle = '#555';
        this.ctx.font = '16px sans-serif';
        this.ctx.textAlign = 'center';
        this.ctx.fillText('等待数据...', w / 2, h / 2);
    }

    _niceStep(vb) {
        const range = Math.max(vb.maxX - vb.minX, vb.maxY - vb.minY);
        const rough = range / 8;
        const mag = Math.pow(10, Math.floor(Math.log10(rough)));
        const norm = rough / mag;
        if (norm < 1.5) return mag;
        if (norm < 3.5) return 2 * mag;
        if (norm < 7.5) return 5 * mag;
        return 10 * mag;
    }

    _drawGrid(vb) {
        const ctx = this.ctx;
        const step = this._niceStep(vb);
        const startX = Math.floor(vb.minX / step) * step;
        const startY = Math.floor(vb.minY / step) * step;

        ctx.strokeStyle = 'rgba(255,255,255,0.08)';
        ctx.lineWidth = 1;
        for (let x = startX; x <= vb.maxX; x += step) {
            const [sx] = this._w2s(x, 0, vb);
            ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, vb.h); ctx.stroke();
        }
        for (let y = startY; y <= vb.maxY; y += step) {
            const [, sy] = this._w2s(0, y, vb);
            ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(vb.w, sy); ctx.stroke();
        }

        ctx.fillStyle = 'rgba(255,255,255,0.4)';
        ctx.font = '10px sans-serif';
        ctx.textAlign = 'center';
        for (let x = startX; x <= vb.maxX; x += step) {
            const [sx, sy] = this._w2s(x, vb.minY, vb);
            ctx.fillText(x.toFixed(0), sx, sy - 4);
        }
        ctx.textAlign = 'right';
        for (let y = startY; y <= vb.maxY; y += step) {
            const [sx, sy] = this._w2s(vb.minX, y, vb);
            ctx.fillText(y.toFixed(0), sx - 4, sy + 3);
        }
    }

    update(stateData) {
        if (!stateData) return;
        this.anchorPoints = stateData.anchor_points || [];
        // 不再从服务器状态获取目标轨迹，由客户端直接设置
        // this.targetTrajectory = stateData.target_trajectory || [];

        if (stateData.current_trajectory && stateData.current_trajectory.length > 0) {
            this.currentTrajectory = stateData.current_trajectory;
        } else {
            const vs = stateData.vessel_state || {};
            if (vs.x !== undefined && vs.y !== undefined) {
                this.currentTrajectory.push([vs.x, vs.y]);
                if (this.currentTrajectory.length > this.maxTrajectoryPoints) {
                    this.currentTrajectory.shift();
                }
            }
        }

        this.lastStateData = stateData;
        this._render();
    }

    setTargetTrajectory(trajectory) {
        this.targetTrajectory = trajectory;
        this._render();
    }

    _render() {
        if (!this._initSize()) return;
        const container = this.canvas.parentElement;
        const w = container.clientWidth;
        const h = container.clientHeight;
        const ctx = this.ctx;

        ctx.clearRect(0, 0, w, h);
        ctx.fillStyle = '#1a1a2e';
        ctx.fillRect(0, 0, w, h);

        const vb = this._getViewBounds();
        this._drawGrid(vb);
        this._drawTargetTrajectory(vb);
        this._drawCurrentTrajectory(vb);
        this._drawRopes(vb);
        this._drawAnchors(vb);
        this._drawVessel(vb);
    }

    _drawAnchors(vb) {
        const ctx = this.ctx;
        for (const a of this.anchorPoints) {
            const [sx, sy] = this._w2s(a[0], a[1], vb);
            ctx.beginPath();
            ctx.arc(sx, sy, 6, 0, Math.PI * 2);
            ctx.fillStyle = '#4CAF50';
            ctx.fill();
            ctx.strokeStyle = '#81C784';
            ctx.lineWidth = 2;
            ctx.stroke();
        }
    }

    _drawVessel(vb) {
        const vs = (this.lastStateData && this.lastStateData.vessel_state) || {};
        if (vs.x === undefined || vs.y === undefined) return;

        const ctx = this.ctx;
        const theta = vs.theta || 0;
        const cosT = Math.cos(theta);
        const sinT = Math.sin(theta);

        const corners = this.ropeAttachPoints.map(p => {
            return this._w2s(
                p[0] * cosT - p[1] * sinT + vs.x,
                p[0] * sinT + p[1] * cosT + vs.y,
                vb
            );
        });

        ctx.beginPath();
        ctx.moveTo(corners[0][0], corners[0][1]);
        ctx.lineTo(corners[1][0], corners[1][1]);
        ctx.lineTo(corners[3][0], corners[3][1]);
        ctx.lineTo(corners[2][0], corners[2][1]);
        ctx.closePath();
        ctx.fillStyle = 'rgba(33, 150, 243, 0.3)';
        ctx.fill();
        ctx.strokeStyle = '#2196F3';
        ctx.lineWidth = 2;
        ctx.stroke();

        const [cx, cy] = this._w2s(vs.x, vs.y, vb);
        ctx.beginPath();
        ctx.arc(cx, cy, 4, 0, Math.PI * 2);
        ctx.fillStyle = '#2196F3';
        ctx.fill();

        const headLen = Math.min(this.vesselLength, 15);
        const [hx, hy] = this._w2s(vs.x + headLen * cosT, vs.y + headLen * sinT, vb);
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(hx, hy);
        ctx.strokeStyle = '#2196F3';
        ctx.lineWidth = 2;
        ctx.stroke();
    }

    _drawRopes(vb) {
        const vs = (this.lastStateData && this.lastStateData.vessel_state) || {};
        if (vs.x === undefined) return;
        const ms = (this.lastStateData && this.lastStateData.motor_state) || {};
        const torques = ms.torques || [0, 0, 0, 0];
        const theta = vs.theta || 0;
        const cosT = Math.cos(theta);
        const sinT = Math.sin(theta);
        const corners = this.ropeAttachPoints.map(p => [
            p[0] * cosT - p[1] * sinT + vs.x,
            p[0] * sinT + p[1] * cosT + vs.y
        ]);

        if (this.anchorPoints.length !== 4) return;
        const ctx = this.ctx;
        for (let i = 0; i < 4; i++) {
            const [ax, ay] = this._w2s(this.anchorPoints[i][0], this.anchorPoints[i][1], vb);
            const [cx, cy] = this._w2s(corners[i][0], corners[i][1], vb);
            const n = Math.min(Math.abs(torques[i] || 0) / 1000, 1);
            ctx.beginPath();
            ctx.moveTo(ax, ay);
            ctx.lineTo(cx, cy);
            ctx.strokeStyle = `rgb(${Math.floor(255 * n)},${Math.floor(255 * (1 - n))},0)`;
            ctx.lineWidth = 3;
            ctx.stroke();
        }
    }

    _drawTargetTrajectory(vb) {
        if (this.targetTrajectory.length < 2) return;
        const ctx = this.ctx;
        ctx.beginPath();
        let [sx, sy] = this._w2s(this.targetTrajectory[0][0], this.targetTrajectory[0][1], vb);
        ctx.moveTo(sx, sy);
        for (let i = 1; i < this.targetTrajectory.length; i++) {
            [sx, sy] = this._w2s(this.targetTrajectory[i][0], this.targetTrajectory[i][1], vb);
            ctx.lineTo(sx, sy);
        }
        ctx.strokeStyle = '#9C27B0';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 5]);
        ctx.stroke();
        ctx.setLineDash([]);
    }

    _drawCurrentTrajectory(vb) {
        if (this.currentTrajectory.length < 2) return;
        const ctx = this.ctx;
        ctx.beginPath();
        let [sx, sy] = this._w2s(this.currentTrajectory[0][0], this.currentTrajectory[0][1], vb);
        ctx.moveTo(sx, sy);
        for (let i = 1; i < this.currentTrajectory.length; i++) {
            [sx, sy] = this._w2s(this.currentTrajectory[i][0], this.currentTrajectory[i][1], vb);
            ctx.lineTo(sx, sy);
        }
        ctx.strokeStyle = '#607D8B';
        ctx.lineWidth = 1;
        ctx.stroke();
    }

    clearTrajectories() {
        this.targetTrajectory = [];
        this.currentTrajectory = [];
    }

    destroy() {}
}

export function createVesselVisualizer(canvasId) {
    return new VesselVisualizer(canvasId);
}
