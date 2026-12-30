import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { EventEmitter } from 'node:events';
export class Connection extends EventEmitter {
    child;
    next = 0;
    pending = new Map();
    constructor(python, root) {
        super();
        this.child = spawn(python, ['-u', '-m', 'agentic.execution.service', '--root', root], { stdio: 'pipe', windowsHide: true,
            env: { ...process.env, PYTHONIOENCODING: 'utf-8', PYTHONDONTWRITEBYTECODE: '1' } });
        createInterface({ input: this.child.stdout }).on('line', line => {
            try {
                const value = JSON.parse(line);
                if (value.event) {
                    this.emit(value.event, value);
                    return;
                }
                const job = this.pending.get(value.id);
                if (!job)
                    return;
                this.pending.delete(value.id);
                if (value.ok)
                    job.resolve(value.result);
                else
                    job.reject(Object.assign(new Error(`${value.error?.message} (${value.error?.code})${value.error?.details?.constraint_id ? ' · ' + value.error.details.constraint_id + ' · 实际=' + JSON.stringify(value.error.details.observed) + ' / 生效值=' + JSON.stringify(value.error.details.effective_value ?? value.error.details.schema) : ''}`), { code: value.error?.code ?? 'client_rpc', details: value.error?.details, error_id: value.error?.details?.error_id ?? value.error?.error_id }));
            }
            catch {
                this.emit('diagnostic', '客户端通信返回了无效数据。');
            }
        });
        this.child.stderr.on('data', data => this.emit('diagnostic', data.toString()));
        const fail = (reason) => { for (const p of this.pending.values())
            p.reject(reason); this.pending.clear(); };
        this.child.on('error', fail);
        this.child.on('exit', () => fail(new Error('执行服务已退出；这不代表已下发的硬件指令被撤销。')));
    }
    request(method, params = {}) {
        const id = ++this.next;
        return new Promise((resolve, reject) => {
            this.pending.set(id, { resolve, reject });
            this.child.stdin.write(JSON.stringify({ id, method, params }) + '\n', error => {
                if (error) {
                    this.pending.delete(id);
                    reject(error);
                }
            });
        });
    }
    close() { this.child.stdin.end(); }
}
