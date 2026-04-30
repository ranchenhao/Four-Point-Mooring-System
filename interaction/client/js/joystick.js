/**
 * 摇杆控制模块
 * 提供2D和1D摇杆控制
 */

export class Joystick2D {
    constructor(containerId, handleId, displayIds, onChange) {
        this.container = document.getElementById(containerId);
        this.handle = document.getElementById(handleId);
        this.displayX = document.getElementById(displayIds.x);
        this.displayY = document.getElementById(displayIds.y);
        this.onChange = onChange;
        
        this.isDragging = false;
        this.centerX = 0;
        this.centerY = 0;
        this.maxRadius = 0;
        this.currentX = 0;
        this.currentY = 0;
        
        this.enabled = true;
        
        this.init();
    }
    
    init() {
        const rect = this.container.getBoundingClientRect();
        this.centerX = rect.width / 2;
        this.centerY = rect.height / 2;
        this.maxRadius = Math.min(rect.width, rect.height) / 2 - 20;
        
        this.handle.style.left = `${this.centerX}px`;
        this.handle.style.top = `${this.centerY}px`;
        
        this.container.addEventListener('mousedown', (e) => this.startDrag(e));
        document.addEventListener('mousemove', (e) => this.onDrag(e));
        document.addEventListener('mouseup', () => this.endDrag());
        
        // 触摸支持
        this.container.addEventListener('touchstart', (e) => this.startDrag(e));
        document.addEventListener('touchmove', (e) => this.onDrag(e));
        document.addEventListener('touchend', () => this.endDrag());
        
        window.addEventListener('resize', () => this.handleResize());
    }
    
    handleResize() {
        const rect = this.container.getBoundingClientRect();
        this.centerX = rect.width / 2;
        this.centerY = rect.height / 2;
        this.maxRadius = Math.min(rect.width, rect.height) / 2 - 20;
        this.reset();
    }
    
    startDrag(e) {
        if (!this.enabled) return;
        
        e.preventDefault();
        this.isDragging = true;
        this.updatePosition(e);
    }
    
    onDrag(e) {
        if (!this.isDragging) return;
        
        e.preventDefault();
        this.updatePosition(e);
    }
    
    endDrag() {
        if (this.isDragging) {
            this.isDragging = false;
            this.reset();
        }
    }
    
    updatePosition(e) {
        const rect = this.container.getBoundingClientRect();
        const clientX = e.clientX || (e.touches && e.touches[0].clientX);
        const clientY = e.clientY || (e.touches && e.touches[0].clientY);
        
        let dx = clientX - rect.left - this.centerX;
        let dy = clientY - rect.top - this.centerY;
        
        const distance = Math.sqrt(dx * dx + dy * dy);
        
        if (distance > this.maxRadius) {
            dx = (dx / distance) * this.maxRadius;
            dy = (dy / distance) * this.maxRadius;
        }
        
        this.currentX = dx / this.maxRadius;
        this.currentY = -dy / this.maxRadius; // Y轴反转
        
        this.handle.style.left = `${this.centerX + dx}px`;
        this.handle.style.top = `${this.centerY + dy}px`;
        
        this.updateDisplay();
        
        if (this.onChange) {
            this.onChange(this.currentX, this.currentY);
        }
    }
    
    reset() {
        this.currentX = 0;
        this.currentY = 0;
        this.handle.style.left = `${this.centerX}px`;
        this.handle.style.top = `${this.centerY}px`;
        this.updateDisplay();
        
        if (this.onChange) {
            this.onChange(0, 0);
        }
    }
    
    updateDisplay() {
        if (this.displayX) {
            this.displayX.textContent = this.currentX.toFixed(2);
        }
        if (this.displayY) {
            this.displayY.textContent = this.currentY.toFixed(2);
        }
    }
    
    setEnabled(enabled) {
        this.enabled = enabled;
        this.container.style.opacity = enabled ? '1' : '0.3';
        this.container.style.pointerEvents = enabled ? 'auto' : 'none';
        
        if (!enabled) {
            this.reset();
        }
    }
    
    getValues() {
        return { x: this.currentX, y: this.currentY };
    }
}

export class Joystick1D {
    constructor(containerId, handleId, displayIds, onChange) {
        this.container = document.getElementById(containerId);
        this.handle = document.getElementById(handleId);
        this.displayX = document.getElementById(displayIds.x);
        this.onChange = onChange;
        
        this.isDragging = false;
        this.centerX = 0;
        this.maxRange = 0;
        this.currentValue = 0;
        
        this.enabled = true;
        
        this.init();
    }
    
    init() {
        const rect = this.container.getBoundingClientRect();
        this.centerX = rect.width / 2;
        this.maxRange = rect.width / 2 - 20;
        
        this.handle.style.left = `${this.centerX}px`;
        
        this.container.addEventListener('mousedown', (e) => this.startDrag(e));
        document.addEventListener('mousemove', (e) => this.onDrag(e));
        document.addEventListener('mouseup', () => this.endDrag());
        
        // 触摸支持
        this.container.addEventListener('touchstart', (e) => this.startDrag(e));
        document.addEventListener('touchmove', (e) => this.onDrag(e));
        document.addEventListener('touchend', () => this.endDrag());
        
        window.addEventListener('resize', () => this.handleResize());
    }
    
    handleResize() {
        const rect = this.container.getBoundingClientRect();
        this.centerX = rect.width / 2;
        this.maxRange = rect.width / 2 - 20;
        this.reset();
    }
    
    startDrag(e) {
        if (!this.enabled) return;
        
        e.preventDefault();
        this.isDragging = true;
        this.updatePosition(e);
    }
    
    onDrag(e) {
        if (!this.isDragging) return;
        
        e.preventDefault();
        this.updatePosition(e);
    }
    
    endDrag() {
        if (this.isDragging) {
            this.isDragging = false;
            this.reset();
        }
    }
    
    updatePosition(e) {
        const rect = this.container.getBoundingClientRect();
        const clientX = e.clientX || (e.touches && e.touches[0].clientX);
        
        let dx = clientX - rect.left - this.centerX;
        
        if (dx > this.maxRange) {
            dx = this.maxRange;
        } else if (dx < -this.maxRange) {
            dx = -this.maxRange;
        }
        
        this.currentValue = dx / this.maxRange;
        
        this.handle.style.left = `${this.centerX + dx}px`;
        
        this.updateDisplay();
        
        if (this.onChange) {
            this.onChange(this.currentValue);
        }
    }
    
    reset() {
        this.currentValue = 0;
        this.handle.style.left = `${this.centerX}px`;
        this.updateDisplay();
        
        if (this.onChange) {
            this.onChange(0);
        }
    }
    
    updateDisplay() {
        if (this.displayX) {
            this.displayX.textContent = this.currentValue.toFixed(2);
        }
    }
    
    setEnabled(enabled) {
        this.enabled = enabled;
        this.container.style.opacity = enabled ? '1' : '0.3';
        this.container.style.pointerEvents = enabled ? 'auto' : 'none';
        
        if (!enabled) {
            this.reset();
        }
    }
    
    getValue() {
        return this.currentValue;
    }
}