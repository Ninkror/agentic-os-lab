import { Box, Container, Editor, ProcessTerminal, ScrollView, TuiAltScreen, VStack, matchesKey, isKeyRelease, isKeyRepeat, visibleWidth, truncateToWidth } from '@earendil-works/pi-tui';
import { Header, Footer, MessageBlock, TaskProgress, Welcome, editorTheme, paint } from './components.js';
import { routeCommand } from '../commands/index.js';
const names = {
    'robot.base_get_state': '读取底盘状态', 'robot.base_drive': '执行有时限底盘控制', 'robot.base_stop': '请求底盘停车',
    'robot.base_move_by': '执行底盘相对平移', 'robot.base_rotate_by': '执行底盘相对转动',
    'robot.get_status': '查询机器人状态', 'robot.get_model': '读取硬件模型', 'robot.camera_capture': '拍摄图像', 'robot.camera_capture_point_cloud': '采集点云',
    'robot.frame_transform_points': '变换坐标', 'robot.joint_get_state': '读取关节反馈', 'robot.arm_get_pose': '计算末端位姿',
    'robot.arm_forward_kinematics': '计算正运动学', 'robot.arm_inverse_kinematics': '计算逆运动学',
    'robot.arm_move_to': '移动机械臂到目标位置', 'robot.arm_move_by': '执行机械臂相对移动',
    'robot.lidar_scan': '读取激光扫描', 'robot.frame_project_xy': '投影平面坐标', 'robot.base_move_simulated': '模拟底盘移动',
    'robot.joint_set_pulses': '设置关节脉冲', 'robot.joint_offset_pulse': '调整关节脉冲', 'robot.gripper_set_opening': '设置夹爪开口',
    'robot.gripper_get_state': '读取夹爪状态', 'system.info': '读取系统信息', 'system.sleep': '等待指定时长', 'llm.chat': '模型请求'
};
export function operationLabel(op) {
    const label = op.capability === 'robot.base_navigate_by'
        ? (op.effective_parameters?.mode === 'plan' ? '检查停车位与导航路径' : '执行底盘导航')
        : names[op.capability] ?? op.capability;
    const reasons = { resources: '等待资源', queue_capacity: '等待队列空位', session_capacity: '等待本会话配额', kind_capacity: '等待同类请求配额', queue_policy: '等待调度', dependencies: '等待前序调用' };
    return op.state === 'queued' && reasons[op.waiting_reason] ? label + ' · ' + reasons[op.waiting_reason] : label;
}
export function operationStep(op) {
    // Navigation previews are read-only even though navigation is a command.
    const preview = op.capability === 'robot.base_navigate_by' && op.effective_parameters?.mode === 'plan';
    const groupable = op.kind === 'compute' || op.kind === 'query' || preview;
    return { id: op.id, name: operationLabel(op), state: op.state, error: op.error?.message,
        group: groupable ? op.capability : undefined,
        scope: JSON.stringify([op.task_id, op.app_call, op.app_call ? op.source_node : null]) };
}
export function approvalText(op) {
    const a = op.approval ?? {};
    const lines = [a.summary ?? '真实硬件动作'];
    if (a.frame_id)
        lines.push('坐标系：' + a.frame_id);
    if (Array.isArray(a.delta_m))
        lines.push('相对位移 XYZ（米）：' + a.delta_m.map((n) => n.toFixed(4)).join('  /  '));
    if (Array.isArray(a.target_position_m))
        lines.push('目标 XYZ（米）：' + a.target_position_m.map((n) => n.toFixed(4)).join('  /  '));
    if (a.joint_id !== undefined)
        lines.push(`舵机 ${a.joint_id}：脉冲增量 ${a.delta_pulse >= 0 ? '+' : ''}${a.delta_pulse}`);
    if (a.opening !== undefined)
        lines.push(`夹爪目标开口：${a.opening}（0 闭合 / 1 张开）`);
    const pulses = a.servo_pulses;
    if (pulses && Object.keys(pulses).length)
        lines.push('舵机目标：' + Object.entries(pulses).map(([id, v]) => `${id} 号 = ${v}`).join('，'));
    if (a.parameters && Object.keys(a.parameters).length)
        lines.push('调用参数：' + JSON.stringify(a.parameters));
    if (a.duration_s !== undefined)
        lines.push(`持续时间：${a.duration_s} 秒`);
    if (a.note)
        lines.push(a.note);
    lines.push('', '输入 YES 仅批准本次动作，NO 拒绝；/stop 停止本对话。');
    return lines.join('\n');
}
class Composer extends Editor {
    mode = 'chat';
    pending = false;
    renderTopBorder(width, hiddenLineCount) {
        const label = (this.pending ? ' 动作确认 · YES 执行 / NO 拒绝 ' : this.mode === 'task' ? ' 任务输入 ' : ' 对话输入 ') + (hiddenLineCount ? ` ↑${hiddenLineCount} ` : '');
        const accent = this.pending || this.mode === 'task' ? paint.amber : paint.cyan;
        const title = truncateToWidth('─' + label, width, '');
        return accent(title) + paint.line('─'.repeat(Math.max(0, width - visibleWidth(title))));
    }
    renderBottomBorder(width, hiddenLineCount) { return paint.line('─'.repeat(Math.max(0, width))); }
}
export async function startUI(conversation, connection, model, terminal = new ProcessTerminal(), workspace) {
    const tui = new TuiAltScreen(terminal, true);
    const transcript = new Container();
    const header = new Header();
    const footer = new Footer();
    header.model = model;
    const editor = new Composer(tui, editorTheme, { paddingX: 2 });
    const inputBox = new Box(1, 0, paint.input);
    inputBox.addChild(editor);
    const scroll = new ScrollView(transcript, { follow: 'end', primary: true, scrollbar: 'auto', scrollbarTrackStyle: paint.line, scrollbarThumbStyle: paint.muted });
    tui.setLayoutRoot(new VStack([header, { component: scroll, grow: 1, basis: 0, minSize: 1 }, { component: inputBox, shrink: 1 }, footer]));
    tui.setFocus(editor);
    let pending = null;
    let stream;
    let streamText = '';
    let card;
    let lastCard;
    let welcome = new Welcome();
    transcript.addChild(welcome);
    function status() {
        header.conversation = conversation.title;
        header.mode = conversation.mode;
        header.busy = conversation.busy;
        editor.mode = conversation.mode;
        editor.pending = Boolean(pending);
        footer.pending = Boolean(pending);
        footer.busy = conversation.busy;
        footer.history = Math.min(100, Math.round((conversation.context.summary.length + conversation.context.messages.reduce((n, m) => n + m.content.length, 0)) / conversation.context.budget * 100));
        tui.requestRender();
    }
    function message(role, text) {
        if (welcome) {
            transcript.removeChild(welcome);
            welcome = undefined;
        }
        const block = new MessageBlock(role, text);
        transcript.addChild(block);
        tui.requestRender();
        return block;
    }
    function step(value) {
        // Ordinary chat does not need an execution timeline.
        if (conversation.mode !== 'task')
            return;
        if (!card) {
            card = new TaskProgress();
            lastCard = card;
            transcript.addChild(card);
        }
        card.update(value);
        tui.requestRender();
    }
    const cards = new Map();
    const streams = new Map();
    const pendingByConversation = new Map();
    const attached = new Set();
    function attach(owner) {
        if (attached.has(owner))
            return;
        attached.add(owner);
        owner.on('mode', () => { if (owner === conversation)
            status(); });
        owner.on('busy', () => { if (owner === conversation)
            status(); });
        owner.on('notice', (text) => { if (owner === conversation)
            message('notice', text); });
        owner.on('step', (value) => {
            if (owner !== conversation)
                return;
            const key = value.turn_id ?? owner.id;
            let progress = cards.get(key);
            if (!progress) {
                progress = new TaskProgress();
                cards.set(key, progress);
                transcript.addChild(progress);
            }
            progress.update(value);
            card = progress;
            lastCard = progress;
            tui.requestRender();
        });
        owner.on('record', (report, meta) => { if (owner === conversation)
            cards.get(meta?.turn_id)?.recordResult(report.ok); });
        owner.on('turn_finished', (meta) => { if (owner === conversation) {
            cards.get(meta.turn_id)?.finish();
            status();
        } });
        owner.on('answer', (text, meta) => {
            if (owner !== conversation)
                return;
            const key = meta?.turn_id ?? owner.id;
            const active = streams.get(key);
            if (active)
                active.block.setText(text);
            else
                streams.set(key, { block: message('assistant', text), text });
            tui.requestRender();
        });
    }
    attach(conversation);
    workspace?.on('selected', (selected) => {
        conversation = selected;
        attach(selected);
        transcript.clear();
        cards.clear();
        streams.clear();
        welcome = undefined;
        for (const item of selected.context.messages)
            message(item.role === 'user' ? 'user' : 'assistant', item.content);
        message('notice', '当前对话：' + selected.title + ' · ' + selected.id + '。其他对话任务继续在 Kernel 运行。');
        pending = (pendingByConversation.get(selected.id) ?? [])[0] ?? null;
        if (pending)
            message('approval', approvalText(pending));
        status();
    });
    connection.on('delta', (event) => {
        if (event.conversation_id && event.conversation_id !== conversation.id)
            return;
        if (event.turn_id && ![...conversation.active.values()].some(r => r.turnId === event.turn_id && !r.cancelled))
            return;
        const key = event.turn_id ?? conversation.id;
        let active = streams.get(key);
        if (!active) {
            active = { block: message('assistant', ''), text: '' };
            streams.set(key, active);
        }
        active.text += event.text;
        active.block.setText(active.text);
        tui.requestRender();
    });
    connection.on('operation', (event) => {
        const owner = event.conversation_id ?? conversation.id;
        const op = event.operation;
        const waiting = (pendingByConversation.get(owner) ?? []).filter(p => p.id !== op.id || op.state === 'awaiting_approval');
        pendingByConversation.set(owner, waiting);
        if (owner !== conversation.id)
            return;
        if (pending?.id === op.id && op.state !== 'awaiting_approval') {
            pending = waiting[0] ?? null;
            status();
        }
        const key = event.turn_id ?? conversation.id;
        let progress = cards.get(key);
        if (!progress) {
            progress = new TaskProgress();
            cards.set(key, progress);
            transcript.addChild(progress);
        }
        progress.update(operationStep(op));
        lastCard = progress;
        tui.requestRender();
    });
    connection.on('approval', (event) => {
        const owner = event.conversation_id ?? conversation.id;
        const op = { ...event.operation, acb_id: event.acb_id, conversation_id: owner };
        const waiting = pendingByConversation.get(owner) ?? [];
        if (!waiting.some(p => p.id === op.id))
            waiting.push(op);
        pendingByConversation.set(owner, waiting);
        if (owner !== conversation.id)
            return;
        pending = waiting[0];
        message('approval', approvalText(op));
        status();
    });
    connection.on('diagnostic', (s) => message('notice', s));
    workspace?.on('deleted', (id) => { pendingByConversation.delete(id); for (const owner of attached)
        if (owner.id === id)
            attached.delete(owner); });
    let closed = false;
    let commandQueue = Promise.resolve();
    function send(text, relation = 'auto') {
        const owner = conversation;
        card = undefined;
        stream = undefined;
        streamText = '';
        message('user', text);
        scroll.scrollToEnd();
        void (relation === 'auto' ? owner.turn(text) : owner.insert(text, relation)).catch(e => { if (owner === conversation)
            message('error', String(e)); });
    }
    let ticker;
    const done = new Promise(resolve => {
        function exit() {
            if (closed)
                return;
            closed = true;
            if (conversation.busy)
                message('notice', '已脱离客户端；任务仍由 Kernel 持有，可重新连接查看。');
            if (ticker)
                clearInterval(ticker);
            tui.stop();
            connection.close();
            resolve();
        }
        function toggleMode() { if (!conversation.busy)
            void conversation.setMode(conversation.mode === 'chat' ? 'task' : 'chat').catch(e => message('error', String(e))); }
        tui.addInputListener(data => {
            // Global listeners run before Pi TUI filters key-up events for the editor.
            // Consume repeats/releases only for our action shortcuts; text/navigation keep repeat behavior.
            if ((isKeyRelease(data) || isKeyRepeat(data)) &&
                (matchesKey(data, 'ctrl+c') || matchesKey(data, 'ctrl+t') || matchesKey(data, 'ctrl+o')))
                return { consume: true };
            if (matchesKey(data, 'ctrl+c')) {
                void conversation.stop().catch(e => message('error', String(e)));
                return { consume: true };
            }
            if (matchesKey(data, 'ctrl+t')) {
                toggleMode();
                return { consume: true };
            }
            if (matchesKey(data, 'ctrl+o')) {
                if (lastCard) {
                    lastCard.expanded = !lastCard.expanded;
                    tui.requestRender();
                }
                return { consume: true };
            }
            return undefined;
        });
        editor.onSubmit = text => {
            const command = text.trim();
            if (!command)
                return;
            if (pending && (command === 'YES' || command === 'NO')) {
                const op = pending;
                const waiting = (pendingByConversation.get(conversation.id) ?? []).filter(p => p.id !== op.id);
                pendingByConversation.set(conversation.id, waiting);
                pending = waiting[0] ?? null;
                editor.setText('');
                status();
                void connection.request('approve', { conversation_id: conversation.id, acb_id: op.acb_id, operation_id: op.id, allow: command === 'YES' }).catch(e => message('error', String(e)));
                return;
            }
            editor.addToHistory(text);
            editor.setText('');
            commandQueue = commandQueue.then(async () => {
                if (closed)
                    return;
                const handled = await routeCommand(text, { current: () => conversation, workspace: workspace, print: s => message('notice', s),
                    exit, send, clear: () => {
                        transcript.clear();
                        cards.clear();
                        streams.clear();
                        stream = undefined;
                        streamText = '';
                        card = undefined;
                        lastCard = undefined;
                        welcome = new Welcome();
                        transcript.addChild(welcome);
                        status();
                    } });
                if (!handled)
                    send(text);
            }).catch(e => { message('error', String(e)); });
        };
    });
    ticker = setInterval(() => { if (conversation.busy) {
        header.frame++;
        tui.requestRender();
    } }, 180);
    status();
    tui.start();
    await done;
}
