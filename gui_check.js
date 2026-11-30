
        let currentSettings = {};

        async function fetchWindows() {
            try {
                const res = await fetch('/api/windows');
                const list = await res.json();
                const sel = document.getElementById('window-select');
                const currentVal = sel.value;
                sel.innerHTML = '';
                list.forEach(w => {
                    const opt = document.createElement('option');
                    opt.value = w.hwnd;
                    opt.textContent = `${w.title} (${w.width}x${w.height})`;
                    if (w.hwnd == currentVal) opt.selected = true;
                    sel.appendChild(opt);
                });
            } catch(e) {
                console.error(e);
            }
        }

        async function bindWindow() {
            const sel = document.getElementById('window-select');
            const hwnd = parseInt(sel.value);
            const title = sel.options[sel.selectedIndex]?.text || '';
            if (!hwnd) return;
            try {
                await fetch('/api/bind', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ hwnd: hwnd, title: title })
                });
            } catch(e) {
                alert('绑定窗口失败: ' + e);
            }
        }

        function updateBoxControls() {
            const enabled = document.getElementById('chk-show-boxes').checked;
            document.getElementById('chk-show-decoys').disabled = !enabled;
            const row = document.getElementById('row-show-decoys');
            row.style.opacity = enabled ? '1' : '0.45';
            row.setAttribute('aria-disabled', String(!enabled));
        }

        function updateMouseMotionSpeedLabel() {
            const slider = document.getElementById('inp-mouse-motion-speed');
            document.getElementById('mouse-motion-speed-value').textContent = `${Number(slider.value).toFixed(1)}×`;
        }

        function updateABCurvesRateLabel() {
            const slider = document.getElementById('inp-mouse-abcurves-rate');
            document.getElementById('mouse-abcurves-rate-value').textContent = `${Number(slider.value).toFixed(1)}×`;
        }

        function updateABCurvesCatchupLabel() {
            const slider = document.getElementById('inp-mouse-abcurves-catchup');
            document.getElementById('mouse-abcurves-catchup-value').textContent = Number(slider.value).toFixed(1);
        }

        function updateOutputHzLabel() {
            const value = Number(document.getElementById('inp-mouse-output-hz').value) || 120;
            document.getElementById('mouse-output-hz-value').textContent = `${value} Hz`;
        }

        function updatePauseRateLabel() {
            const value = Number(document.getElementById('inp-mouse-pause-rate').value) || 0;
            document.getElementById('mouse-pause-rate-value').textContent =
                value === 0 ? '关闭' : `${value.toFixed(1)} 次/秒`;
        }

        function updatePauseMsLabel() {
            const value = Number(document.getElementById('inp-mouse-pause-ms').value) || 0;
            document.getElementById('mouse-pause-ms-value').textContent = `${value} ms`;
        }

        function updateMouseMotionControls() {
            const enabled = document.getElementById('chk-mouse-humanized').checked;
            const backendRow = document.getElementById('row-mouse-motion-backend');
            const speedRow = document.getElementById('row-mouse-motion-speed');
            const rateRow = document.getElementById('row-mouse-abcurves-rate');
            const catchupRow = document.getElementById('row-mouse-abcurves-catchup');
            const ffLeadRow = document.getElementById('row-mouse-feedforward-lead');
            const coastRow = document.getElementById('row-mouse-target-coast');
            const settleRow = document.getElementById('row-mouse-bezier-settle');
            const smoothRow = document.getElementById('row-mouse-bezier-smooth');
            const backend = document.getElementById('sel-mouse-motion-backend').value;
            document.getElementById('sel-mouse-motion-backend').disabled = !enabled;
            document.getElementById('inp-mouse-motion-speed').disabled = !enabled;
            const rateVisible = enabled && backend === 'abcurves';
            document.getElementById('inp-mouse-abcurves-rate').disabled = !rateVisible;
            document.getElementById('inp-mouse-abcurves-catchup').disabled = !rateVisible;
            rateRow.style.display = rateVisible ? '' : 'none';
            catchupRow.style.display = rateVisible ? '' : 'none';
            // 前馈与外推作用于阻尼与贝塞尔两个后端（abcurves 不消费目标速度）。
            const ffVisible = enabled && (backend === 'damped' || backend === 'bezier');
            document.getElementById('chk-mouse-feedforward').disabled = !ffVisible;
            document.getElementById('inp-mouse-feedforward-lead').disabled = !ffVisible;
            document.getElementById('inp-mouse-target-coast').disabled = !ffVisible;
            ffLeadRow.style.display = ffVisible ? '' : 'none';
            coastRow.style.display = ffVisible ? '' : 'none';
            // 贴脸死区只属于贝塞尔后端。
            const settleVisible = enabled && backend === 'bezier';
            document.getElementById('inp-mouse-bezier-settle').disabled = !settleVisible;
            settleRow.style.display = settleVisible ? '' : 'none';
            document.getElementById('inp-mouse-bezier-smooth').disabled = !settleVisible;
            smoothRow.style.display = settleVisible ? '' : 'none';
            const profileRow = document.getElementById('row-mouse-bezier-profile');
            if (profileRow) {
                document.getElementById('inp-mouse-bezier-profile').disabled = !settleVisible;
                profileRow.style.display = settleVisible ? '' : 'none';
            }
            // 输出节拍与停顿节奏对所有后端都生效（它们是输出层，不是轨迹层）。
            const outputRow = document.getElementById('row-mouse-output-hz');
            document.getElementById('inp-mouse-output-hz').disabled = !enabled;
            if (outputRow) outputRow.style.display = enabled ? '' : 'none';
            const pauseOn = enabled && document.getElementById('chk-mouse-pause').checked;
            document.getElementById('chk-mouse-pause').disabled = !enabled;
            document.getElementById('inp-mouse-pause-rate').disabled = !pauseOn;
            document.getElementById('inp-mouse-pause-ms').disabled = !pauseOn;
            const pauseRateRow = document.getElementById('row-mouse-pause-rate');
            const pauseMsRow = document.getElementById('row-mouse-pause-ms');
            if (pauseRateRow) pauseRateRow.style.display = pauseOn ? '' : 'none';
            if (pauseMsRow) pauseMsRow.style.display = pauseOn ? '' : 'none';
            for (const row of [backendRow, speedRow, outputRow]) {
                row.style.opacity = enabled ? '1' : '0.45';
                row.setAttribute('aria-disabled', String(!enabled));
            }
        }

        function updateFeedforwardLeadLabel() {
            const value = Number(document.getElementById('inp-mouse-feedforward-lead').value) || 0;
            document.getElementById('mouse-feedforward-lead-value').textContent = value + ' ms';
        }

        function updateBezierSmoothLabel() {
            const value = Number(document.getElementById('inp-mouse-bezier-smooth').value) || 0;
            document.getElementById('mouse-bezier-smooth-value').textContent = value === 0 ? '关闭' : (value + ' ms');
        }

        function updateBezierSettleLabel() {
            const value = Number(document.getElementById('inp-mouse-bezier-settle').value) || 0;
            document.getElementById('mouse-bezier-settle-value').textContent = value === 0 ? '关闭' : (value.toFixed(1) + ' px');
        }

        function updateTargetCoastLabel() {
            const value = Number(document.getElementById('inp-mouse-target-coast').value) || 0;
            document.getElementById('mouse-target-coast-value').textContent = value === 0 ? '关闭' : (value + ' ms');
        }

        function updateMouseBackendStatus(runtime) {
            const elem = document.getElementById('mouse-backend-status');
            if (!elem) return;
            const labels = { damped: '阻尼', abcurves: 'ABCurves', bezier: 'HumanCursor 贝塞尔' };
            if (!runtime) {
                elem.style.color = 'var(--text-secondary)';
                elem.textContent = '等待轨迹运行状态';
            } else if (runtime.error) {
                elem.style.color = '#f87171';
                elem.textContent = `实验模式失败，已回退阻尼：${runtime.error}`;
            } else {
                elem.style.color = 'var(--text-secondary)';
                const hz = runtime.output_hz ? `；节拍 ${runtime.output_hz} Hz` : '';
                const pause = runtime.pause_enabled
                    ? `；停顿 ${runtime.pause_count || 0} 次 / ${Number(runtime.pause_seconds || 0).toFixed(1)} s`
                    : '；停顿关闭';
                elem.textContent = `选择：${labels[runtime.selected] || runtime.selected}；执行：${labels[runtime.active] || runtime.active}${hz}${pause}`;
            }
        }

        async function loadSettings() {
            try {
                const res = await fetch('/api/settings');
                const data = await res.json();
                currentSettings = data;
                document.getElementById('chk-show-boxes').checked = (data.show_detection_boxes !== false);
                document.getElementById('chk-show-decoys').checked = (data.show_decoy_boxes !== false);
                updateBoxControls();
                document.getElementById('chk-mouse-control').checked = !!data.mouse_control_enabled;
                document.getElementById('chk-mouse-humanized').checked = (data.mouse_humanized_enabled !== false);
                const motionBackend = ['damped', 'abcurves', 'bezier'].includes(data.mouse_motion_backend) ? data.mouse_motion_backend : 'damped';
                document.getElementById('sel-mouse-motion-backend').value = motionBackend;
                updateMouseBackendStatus(data.mouse_motion);
                const motionSpeed = Number(data.mouse_motion_speed);
                document.getElementById('inp-mouse-motion-speed').value = Number.isFinite(motionSpeed) ? Math.max(0.5, Math.min(2.0, motionSpeed)) : 1.0;
                updateMouseMotionSpeedLabel();
                const outputHz = Number(data.mouse_output_hz);
                document.getElementById('inp-mouse-output-hz').value = Number.isFinite(outputHz) ? Math.max(60, Math.min(250, outputHz)) : 250;
                updateOutputHzLabel();
                document.getElementById('chk-mouse-pause').checked = (data.mouse_pause_enabled !== false);
                const pauseRate = Number(data.mouse_pause_rate_hz);
                document.getElementById('inp-mouse-pause-rate').value = Number.isFinite(pauseRate) ? Math.max(0, Math.min(2, pauseRate)) : 0.4;
                updatePauseRateLabel();
                const pauseMs = Number(data.mouse_pause_ms);
                document.getElementById('inp-mouse-pause-ms').value = Number.isFinite(pauseMs) ? Math.max(40, Math.min(200, pauseMs)) : 60;
                updatePauseMsLabel();
                document.getElementById('chk-mouse-feedforward').checked = (data.mouse_feedforward_enabled !== false);
                const ffLead = Number(data.mouse_feedforward_lead_ms);
                document.getElementById('inp-mouse-feedforward-lead').value = Number.isFinite(ffLead) ? Math.max(0, Math.min(150, ffLead)) : 60;
                const smoothMs = Number(data.mouse_target_smooth_ms);
                document.getElementById('inp-mouse-bezier-smooth').value = Number.isFinite(smoothMs) ? Math.max(0, Math.min(120, smoothMs)) : 40;
                updateBezierSmoothLabel();
                const settlePx = Number(data.mouse_bezier_settle_px);
                document.getElementById('inp-mouse-bezier-settle').value = Number.isFinite(settlePx) ? Math.max(0, Math.min(8, settlePx)) : 3;
                updateBezierSettleLabel();
                const profileInput = document.getElementById('inp-mouse-bezier-profile');
                if (profileInput && document.activeElement !== profileInput) {
                    profileInput.value = String(data.mouse_bezier_profile ?? '');
                }
                updateFeedforwardLeadLabel();
                const coastMs = Number(data.mouse_target_coast_ms);
                document.getElementById('inp-mouse-target-coast').value = Number.isFinite(coastMs) ? Math.max(0, Math.min(200, coastMs)) : 80;
                updateTargetCoastLabel();
                const abcRate = Number(data.mouse_abcurves_time_rate);
                document.getElementById('inp-mouse-abcurves-rate').value = Number.isFinite(abcRate) ? Math.max(0.5, Math.min(8.0, abcRate)) : 2.5;
                updateABCurvesRateLabel();
                const abcCatchup = Number(data.mouse_abcurves_catchup_gain);
                document.getElementById('inp-mouse-abcurves-catchup').value = Number.isFinite(abcCatchup) ? Math.max(0, Math.min(20, abcCatchup)) : 5;
                updateABCurvesCatchupLabel();
                updateMouseMotionControls();
                document.getElementById('inp-mouse-hotkey').value = data.mouse_interrupt_hotkey || 'F7';
                document.getElementById('chk-replay-record').checked = (data.replay_record_enabled !== false);
                document.getElementById('inp-replay-hotkey').value = data.replay_hotkey || 'Alt+F10';
            } catch(e) {
                console.error(e);
            }
        }

        async function saveSettings() {
            const payload = {
                show_detection_boxes: document.getElementById('chk-show-boxes').checked,
                show_decoy_boxes: document.getElementById('chk-show-decoys').checked,
                mouse_control_enabled: document.getElementById('chk-mouse-control').checked,
                mouse_interrupt_hotkey: document.getElementById('inp-mouse-hotkey').value.trim() || 'F7',
                mouse_humanized_enabled: document.getElementById('chk-mouse-humanized').checked,
                mouse_motion_backend: document.getElementById('sel-mouse-motion-backend').value,
                mouse_motion_speed: Math.max(0.5, Math.min(2.0, Number(document.getElementById('inp-mouse-motion-speed').value) || 1.0)),
                mouse_output_hz: Math.max(60, Math.min(250, Number(document.getElementById('inp-mouse-output-hz').value) || 250)),
                mouse_pause_enabled: document.getElementById('chk-mouse-pause').checked,
                mouse_pause_rate_hz: Math.max(0, Math.min(2, Number(document.getElementById('inp-mouse-pause-rate').value) || 0)),
                mouse_pause_ms: Math.max(40, Math.min(200, Number(document.getElementById('inp-mouse-pause-ms').value) || 60)),
                mouse_feedforward_enabled: document.getElementById('chk-mouse-feedforward').checked,
                mouse_feedforward_lead_ms: Math.max(0, Math.min(150, Number(document.getElementById('inp-mouse-feedforward-lead').value) || 0)),
                mouse_bezier_settle_px: Math.max(0, Math.min(8, Number(document.getElementById('inp-mouse-bezier-settle').value) || 0)),
                mouse_target_smooth_ms: Math.max(0, Math.min(120, Number(document.getElementById('inp-mouse-bezier-smooth').value) || 0)),
                mouse_bezier_profile: String(document.getElementById('inp-mouse-bezier-profile').value || '').trim(),
                mouse_target_coast_ms: Math.max(0, Math.min(200, Number(document.getElementById('inp-mouse-target-coast').value) || 0)),
                mouse_abcurves_time_rate: Math.max(0.5, Math.min(8.0, Number(document.getElementById('inp-mouse-abcurves-rate').value) || 2.5)),
                mouse_abcurves_catchup_gain: Math.max(0, Math.min(20, Number(document.getElementById('inp-mouse-abcurves-catchup').value) || 0)),
                replay_record_enabled: document.getElementById('chk-replay-record').checked,
                replay_hotkey: document.getElementById('inp-replay-hotkey').value.trim() || 'Alt+F10'
            };
            try {
                const res = await fetch('/api/settings', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify(payload)
                });
                const data = await res.json();
                if (data.status === 'ok') {
                    currentSettings = data.settings;
                }
            } catch(e) {
                alert('保存设置失败: ' + e);
            }
        }

        function getFalseLockParams() {
            let dur = parseFloat(document.getElementById('inp-fl-duration').value);
            let dist = parseFloat(document.getElementById('inp-fl-distance').value);
            if (isNaN(dur) || dur <= 0) dur = 1.0;
            if (isNaN(dist) || dist <= 0) dist = 200.0;
            dur = Math.max(0.1, Math.min(10.0, Math.round(dur * 10) / 10));
            dist = Math.max(20.0, Math.min(800.0, Math.round(dist)));
            return { duration: dur, distance: dist };
        }

        function updateFalseLockButtonText() {
            const btnText = document.getElementById('btn-false-lock-text');
            if (!btnText) return;
            const btn = document.getElementById('btn-false-lock');
            if (btn && btn.disabled && btnText.textContent.includes('注入中')) return;
            const { duration, distance } = getFalseLockParams();
            btnText.textContent = `⚡ 注入人为随机误锁 (t=${duration.toFixed(1)}s, l=${distance.toFixed(0)}px)`;
            try {
                localStorage.setItem('fl_duration', duration);
                localStorage.setItem('fl_distance', distance);
            } catch(e) {}
        }

        function applyFalseLockPreset(dur, dist) {
            document.getElementById('inp-fl-duration').value = dur;
            document.getElementById('inp-fl-distance').value = dist;
            updateFalseLockButtonText();
        }

        function initFalseLockControls() {
            try {
                const savedDur = localStorage.getItem('fl_duration');
                const savedDist = localStorage.getItem('fl_distance');
                if (savedDur) document.getElementById('inp-fl-duration').value = savedDur;
                if (savedDist) document.getElementById('inp-fl-distance').value = savedDist;
            } catch(e) {}
            updateFalseLockButtonText();
        }

        async function injectFalseLock() {
            const btn = document.getElementById('btn-false-lock');
            const btnText = document.getElementById('btn-false-lock-text');
            const msg = document.getElementById('false-lock-msg');
            const { duration, distance } = getFalseLockParams();

            btn.disabled = true;
            btn.style.opacity = '0.7';
            msg.style.color = '#fbbf24';
            msg.textContent = `正在发送误锁指令 (t=${duration.toFixed(1)}s, l=${distance.toFixed(0)}px)...`;
            try {
                const res = await fetch('/api/false_lock', {
                    method: 'POST',
                    headers: {'Content-Type': 'application/json'},
                    body: JSON.stringify({ duration: duration, distance: distance })
                });
                const data = await res.json();
                if (data.status === 'ok') {
                    msg.style.color = '#22c55e';
                    msg.textContent = data.message;
                    let rem = data.duration || duration;
                    if (btnText) btnText.textContent = `⏳ 误锁注入中 (${rem.toFixed(1)}s)...`;
                    const timer = setInterval(() => {
                        rem -= 0.1;
                        if (rem <= 0.05) {
                            clearInterval(timer);
                            btn.disabled = false;
                            btn.style.opacity = '1';
                            updateFalseLockButtonText();
                            msg.style.color = '#38bdf8';
                            msg.textContent = `误锁已释放，算法正在自愈复锁！(偏离: ${data.distance || distance}px, 角度: ${data.angle_deg || 0}°)`;
                            setTimeout(() => { if (msg.textContent.includes('自愈复锁')) msg.textContent = ''; }, 4000);
                        } else {
                            if (btnText) btnText.textContent = `⏳ 误锁注入中 (${rem.toFixed(1)}s)...`;
                        }
                    }, 100);
                } else {
                    msg.style.color = '#f97316';
                    msg.textContent = data.message || '注入失败';
                    btn.disabled = false;
                    btn.style.opacity = '1';
                    updateFalseLockButtonText();
                    setTimeout(() => { if (msg.textContent === data.message) msg.textContent = ''; }, 4000);
                }
            } catch(e) {
                msg.style.color = '#ef4444';
                msg.textContent = '请求异常: ' + e;
                btn.disabled = false;
                btn.style.opacity = '1';
                updateFalseLockButtonText();
            }
        }

        async function shutdownServer() {
            if (!confirm('确认要关闭后台 Web 服务进程吗？关闭后需重新运行启动脚本。')) {
                return;
            }
            try {
                await fetch('/api/shutdown', { method: 'POST' });
                alert('服务已关闭，页面即将断开连接。');
                window.close();
            } catch(e) {
                alert('服务已关闭');
            }
        }

        async function selectLocalModel(usePath = false) {
            try {
                const body = usePath ? {path: document.getElementById('model-path').value.trim()} : {};
                const res = await fetch('/api/model/select', {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
                const data = await res.json();
                if (!res.ok) throw new Error(data.error || '无法选择模型');
                document.getElementById('model-selection-panel').dataset.requested = 'true';
                if (usePath) document.getElementById('model-path').value = '';
                await updateStatus();
            } catch(e) { alert('模型选择失败：' + e.message); }
        }

        let identityReloadSubmitting = false;
        let identityReloadPendingId = null;
        let identityReloadError = '';
        let identityReloadDeadline = 0;

        function setIdentityControlsDisabled(disabled) {
            for (const id of ['btn-identity-pick', 'btn-identity-load', 'identity-path']) {
                document.getElementById(id).disabled = disabled;
            }
        }

        async function selectIdentityModel(usePath = false) {
            const body = usePath ? {path: document.getElementById('identity-path').value.trim()} : {};
            return requestIdentityModel('/api/identity/select', body, usePath);
        }

        async function requestIdentityModel(url, body = {}, clearPath = false) {
            if (identityReloadSubmitting || identityReloadPendingId !== null) return;
            identityReloadSubmitting = true;
            identityReloadError = '';
            const result = document.getElementById('identity-selection-result');
            setIdentityControlsDisabled(true);
            result.textContent = '正在提交权重加载请求…';
            result.style.color = '#fef3c7';
            const controller = new AbortController();
            const timer = setTimeout(() => controller.abort(), 8000);
            try {
                const res = await fetch(url, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body), signal: controller.signal, cache: 'no-store'});
                const data = await res.json();
                if (!res.ok) throw new Error(data.error || '无法重新加载身份权重');
                if (!Number.isInteger(data.request_id)) throw new Error('后台版本未更新，请重启网页服务后刷新页面。');
                identityReloadPendingId = data.request_id;
                // Native file selection may stay open as long as the user needs.
                identityReloadDeadline = 0;
                document.getElementById('identity-selection-panel').dataset.requested = 'true';
                if (clearPath) document.getElementById('identity-path').value = '';
                result.textContent = '请求已接收，正在读取并校验当前 JSON…';
                identityReloadSubmitting = false;
                await updateStatus();
            } catch(e) {
                identityReloadPendingId = null;
                identityReloadError = e.name === 'AbortError' ? '重载请求超时，请检查网页服务。' : '重载请求失败：' + e.message;
                result.textContent = identityReloadError;
                result.style.color = '#fca5a5';
                setIdentityControlsDisabled(false);
            } finally {
                clearTimeout(timer);
                identityReloadSubmitting = false;
            }
        }

        function updateIdentityStatus(data) {
            const model = data.identity_model || {};
            const result = document.getElementById('identity-selection-result');
            if (identityReloadPendingId !== null) {
                if ((model.completed_request_id || 0) >= identityReloadPendingId) {
                    identityReloadPendingId = null;
                } else if (model.phase === 'selecting') {
                    identityReloadDeadline = 0;
                } else if (!identityReloadDeadline) {
                    identityReloadDeadline = Date.now() + 10000;
                } else if (Date.now() > identityReloadDeadline) {
                    identityReloadPendingId = null;
                    identityReloadError = '尚未收到重载结果，请检查后台是否仍在运行。';
                }
            }
            const pending = identityReloadSubmitting || identityReloadPendingId !== null || !!model.busy;
            if (identityReloadError) {
                result.textContent = identityReloadError;
                result.style.color = '#fca5a5';
            } else if (pending) {
                result.textContent = identityReloadSubmitting ? '正在提交权重加载请求…' :
                    model.phase === 'selecting' ? '请在运行服务器的电脑上选择 JSON 文件；取消会保留原权重。' : '正在读取并校验 JSON…';
                result.style.color = '#fef3c7';
            } else if (model.completed_request_id > 0) {
                result.textContent = model.last_message + (model.last_completed_at ? ' 完成时间：' + model.last_completed_at : '');
                result.style.color = model.last_result === 'success' ? '#86efac' : model.last_result === 'cancelled' ? '#cbd5e1' : '#fca5a5';
            } else {
                result.textContent = model.last_loaded_at ? '最近加载时间：' + model.last_loaded_at : '尚未成功加载身份权重。';
                result.style.color = model.ready ? '#86efac' : '#fca5a5';
            }
            let message = model.ready ? '身份评分权重已加载。' : '身份评分权重不可用，识别已暂停。';
            if (model.busy) message += ' 正在重新加载，请稍候。';
            if (model.error) message += (model.ready ? ' 重新加载失败，继续使用已加载的权重：' : ' 加载错误：') + model.error;
            message += ' 文件：' + (model.path || 'identity_motion_v1.json');
            document.getElementById('identity-message').textContent = message;
            updateSelectionPanel('identity', {...model, busy: pending});
            setIdentityControlsDisabled(pending || ['ACTIVE', 'COUNTDOWN'].includes(data.state));
            document.getElementById('btn-identity-pick').textContent = model.phase === 'selecting' ? '等待选择 JSON…' : '选择本地 .json 文件';
        }

        function updateSelectionPanel(kind, model) {
            const panel = document.getElementById(kind + '-selection-panel');
            const ready = !!model.ready;
            const busy = !!model.busy;
            const wasBusy = panel.dataset.busy === 'true';
            const signature = JSON.stringify([model.path || '', model.sha256 || '', model.last_loaded_at || '', !!model.manually_selected]);
            panel.classList.toggle('is-ready', ready);
            const title = kind === 'model' ? 'YOLO 模型选择' : '身份权重选择';
            document.getElementById(kind + '-selection-summary').textContent = title +
                (ready ? ' · 已加载 · ' + (model.path || '当前文件') : ' · 未加载') + (busy ? ' · 正在选择或加载…' : '');
            // Collapse only on load completion/change, so polling never closes
            // a loaded panel that the user deliberately expanded to change files.
            if (ready && !busy && !model.error && (panel.dataset.ready !== 'true' ||
                signature !== panel.dataset.signature || wasBusy || panel.dataset.requested === 'true')) {
                panel.open = false;
            } else if ((!ready && panel.dataset.ready !== 'false') || (busy && !wasBusy) ||
                       (model.error && model.error !== panel.dataset.error)) {
                panel.open = true;
            }
            if (!busy) panel.dataset.requested = 'false';
            panel.dataset.ready = String(ready);
            panel.dataset.busy = String(busy);
            panel.dataset.signature = signature;
            panel.dataset.error = model.error || '';
        }

        function updateLoadWarning(data) {
            const missing = [];
            for (const [title, model] of [['YOLO 模型', data.model || {}], ['身份评分权重', data.identity_model || {}]]) {
                if (!model.ready) missing.push(title + '未加载。' + (model.busy ? '正在选择或校验文件。' : '') +
                    (model.error ? '加载提示：' + model.error : ''));
            }
            const banner = document.getElementById('load-warning');
            banner.hidden = missing.length === 0;
            banner.textContent = missing.join(' ') + (missing.length ? ' 识别已暂停，请在下方选择有效文件。' : '');
        }

        function updateModelStatus(data) {
            const model = data.model || {};
            const disabled = !!model.busy || ['ACTIVE', 'COUNTDOWN'].includes(data.state);
            document.getElementById('btn-model-pick').disabled = disabled;
            document.getElementById('btn-model-load').disabled = disabled;
            const current = model.ready ? '当前模型：' + model.path : '尚无可用模型，识别暂停。';
            let message = model.manually_selected ? '已选择本地 PT 模型。' : '';
            if (!model.manually_selected && model.ready) message += ' 当前使用' + (model.source === 'environment' ? '环境变量指定的模型。' : '包内默认模型。');
            if (model.busy) message += model.phase === 'selecting' ? ' 请在本机文件选择窗口中选择文件。' : ' 正在加载并验证模型，请稍候。';
            document.getElementById('model-message').textContent = message + ' ' + current + (model.error ? ' 加载提示：' + model.error : '');
            updateSelectionPanel('model', model);
            const coverage = data.initial_target_coverage;
            document.getElementById('model-coverage').textContent = coverage?.model_missing_target_suspected
                ? '开局白色目标持续未被 YOLO 匹配，模型可能未覆盖该图形；已记录日志。OpenCV 回退尚未启用。'
                : coverage?.status === 'insufficient_evidence' ? '开局白色目标可见证据不足，无法判断模型是否覆盖该图形。' : '';
        }

        async function updateStatus() {
            try {
                const res = await fetch('/api/status', {cache: 'no-store'});
                const data = await res.json();
                updateModelStatus(data);
                updateIdentityStatus(data);
                updateLoadWarning(data);
                
                if (data.version) {
                    const identity = data.runtime;
                    const label = identity ? `${data.algorithm_version} | ${identity.code_sha256.slice(0, 12)} | ${identity.instance_id.slice(0, 8)}` : data.version;
                    const vElem = document.getElementById('val-version');
                    if (vElem) vElem.textContent = label;
                    const bElem = document.getElementById('app-version-badge');
                    if (bElem) bElem.textContent = label;
                }
                if (data.build_time) {
                    const btElem = document.getElementById('build-time-tag');
                    if (btElem) btElem.textContent = 'Build: ' + data.build_time;
                }

                document.getElementById('val-fps').textContent = (data.performance?.processing_fps ?? data.fps).toFixed(1);
                document.getElementById('val-capture-fps').textContent = data.fps.toFixed(1);
                document.getElementById('val-preview-fps').textContent = (data.performance?.preview_fps ?? 0).toFixed(1);
                document.getElementById('val-backend').textContent = data.capture_mode;
                document.getElementById('val-state').textContent = data.state;
                document.getElementById('val-shape').textContent = data.target_shape;
                document.getElementById('val-session').textContent = data.session_frames;
                
                if (data.detected_box) {
                    const [bx, by, bw, bh] = data.detected_box;
                    document.getElementById('val-box').textContent = `[${bx},${by} ${bw}x${bh}]`;
                } else {
                    document.getElementById('val-box').textContent = 'None';
                }

                if (data.predicted_center) {
                    const [cx, cy] = data.predicted_center;
                    document.getElementById('val-center').textContent = `(${cx}, ${cy})`;
                } else {
                    document.getElementById('val-center').textContent = 'None';
                }

                if (data.diff_center) {
                    const [dx, dy] = data.diff_center;
                    document.getElementById('val-diff').textContent = `(${dx}, ${dy})`;
                } else {
                    document.getElementById('val-diff').textContent = 'None';
                }

                const badge = document.getElementById('global-status-badge');
                if (!data.recognition_ready) {
                    badge.className = 'badge badge-warning';
                    badge.textContent = 'STATUS: 模型或身份权重未就绪（识别暂停）';
                } else if (data.state === 'ACTIVE') {
                    badge.className = 'badge badge-tracking';
                    badge.textContent = 'STATUS: 小游戏运行中 (ACTIVE - 正在记录日志)';
                } else if (data.state === 'COUNTDOWN') {
                    badge.className = 'badge badge-warning';
                    badge.textContent = 'STATUS: 【预警】测谎小游戏即将开始 (COUNTDOWN 3秒倒计时中)';
                } else if (data.is_capturing) {
                    badge.className = 'badge badge-online';
                    badge.textContent = 'STATUS: 待机极速监视中 (IDLE - 双轨哨兵已就绪)';
                } else {
                    badge.className = 'badge badge-idle';
                    badge.textContent = 'STATUS: 未选择窗口';
                }

                // 鼠标目标屏幕坐标更新
                const targetElem = document.getElementById('val-mouse-target');
                if (data.mouse_target_screen) {
                    targetElem.textContent = `(${data.mouse_target_screen[0]}, ${data.mouse_target_screen[1]})`;
                } else {
                    targetElem.textContent = '--';
                }

                // 鼠标状态标签更新
                const mousePill = document.getElementById('pill-mouse-status');
                if (!document.getElementById('chk-mouse-control').checked) {
                    mousePill.className = 'status-pill pill-off';
                    mousePill.textContent = '未启用';
                } else if (data.mouse_interrupted) {
                    mousePill.className = 'status-pill pill-interrupted';
                    mousePill.textContent = '已暂停跟随 (松开中断键后再按一次恢复)';
                } else if (data.state === 'ACTIVE' && data.mouse_active) {
                    mousePill.className = 'status-pill pill-active';
                    if (data.mouse_target_screen) {
                        mousePill.textContent = `跟随中 (${data.mouse_target_screen[0]}, ${data.mouse_target_screen[1]})`;
                    } else {
                        mousePill.textContent = '跟随中';
                    }
                } else {
                    mousePill.className = 'status-pill pill-active';
                    mousePill.textContent = '已就绪 (等待小游戏)';
                }
                updateMouseBackendStatus(data.mouse_motion);

                if (data.target_title) {
                    document.getElementById('stream-info-tag').textContent = data.target_title;
                }

                const flElem = document.getElementById('val-false-lock');
                if (flElem) {
                    if (data.false_lock && data.false_lock.active) {
                        flElem.innerHTML = `<span style="color: #ef4444; font-weight: 700;">⚡ 误锁中 (${data.false_lock.remaining_sec.toFixed(1)}s)</span>`;
                    } else {
                        flElem.innerHTML = '<span style="color: #94a3b8;">正常</span>';
                    }
                }

                // 误锁测试卡片徽章更新
                const flBadge = document.getElementById('badge-false-lock');
                if (flBadge) {
                    if (data.false_lock && data.false_lock.active) {
                        flBadge.className = 'badge badge-warning';
                        flBadge.style.color = '#ef4444';
                        flBadge.textContent = `⚡ 误锁中 (${data.false_lock.remaining_sec.toFixed(1)}s)`;
                    } else if (data.state === 'ACTIVE') {
                        flBadge.className = 'badge badge-online';
                        flBadge.style.color = '';
                        flBadge.textContent = '就绪 (可注入误锁)';
                    } else if (data.state === 'COUNTDOWN') {
                        flBadge.className = 'badge badge-warning';
                        flBadge.style.color = '';
                        flBadge.textContent = '就绪 (倒计时)';
                    } else {
                        flBadge.className = 'badge badge-idle';
                        flBadge.style.color = '';
                        flBadge.textContent = '待机 (等待小游戏)';
                    }
                }
            } catch(e) {
                console.error(e);
            }
        }

        async function fetchLogs() {
            try {
                const res = await fetch('/api/logs');
                const sessions = await res.json();
                const container = document.getElementById('session-container');
                if (!sessions || sessions.length === 0) {
                    container.innerHTML = '<div style="color: var(--text-secondary); font-size: 0.85rem; text-align: center; padding: 20px 0;">等待小游戏触发后自动记录...</div>';
                    return;
                }
                container.innerHTML = '';
                sessions.forEach(s => {
                    const div = document.createElement('div');
                    div.className = 'session-item';
                    const isRecording = s.status === 'RECORDING';
                    const tagHtml = isRecording ? 
                        '<span class="tag-recording">● 正在记录</span>' : 
                        '<span class="tag-done">已完成</span>';
                    const roiStr = s.initial_roi ? `[${s.initial_roi.join(',')}]` : '未捕获';
                    
                    div.innerHTML = `
                        <div class="session-item-header">
                            <span style="font-weight: 600; color: #f8fafc;">${s.id}</span>
                            ${tagHtml}
                        </div>
                        <div class="session-item-body">
                            <div>开始: ${s.start_time}</div>
                            <div>游戏ROI: <span style="font-family: monospace; color: var(--accent);">${roiStr}</span></div>
                            <div>记录帧数: <b>${s.total_frames}</b> 帧 (${s.duration_sec.toFixed(2)}s)</div>
                        </div>
                        <div class="session-actions">
                            <a class="btn-primary" href="/api/logs/download?id=${s.id}&format=csv" download="${s.id}.csv">导出 CSV</a>
                            <a class="btn-secondary" href="/api/logs/download?id=${s.id}&format=json" download="${s.id}.json">导出 JSON</a>
                        </div>
                    `;
                    container.appendChild(div);
                });
            } catch(e) {
                console.error(e);
            }
        }

        fetchWindows();
        loadSettings();
        initFalseLockControls();
        fetchLogs();
        setInterval(updateStatus, 300);
        setInterval(fetchLogs, 1500);
    