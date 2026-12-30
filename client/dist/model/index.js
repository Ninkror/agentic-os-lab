export class Model {
    connection;
    contextTokens = 64000;
    outputTokens = 8192;
    constructor(connection) {
        this.connection = connection;
    }
    async complete(messages, stream = false, options = {}) {
        // Conservative UTF-8 estimate; provider tokenizer/window remains authoritative.
        const estimate = (items) => items.reduce((n, m) => n + Math.ceil(Buffer.byteLength(m.content, 'utf8') / 2) + 16, 0);
        messages = messages.map(m => ({ ...m }));
        if (estimate(messages) > this.contextTokens - this.outputTokens)
            throw Object.assign(new Error('当前请求超过模型上下文预算；历史未被静默删除。'), { code: 'context_budget', details: { constraint_id: 'client.context_tokens', observed: estimate(messages), effective_value: this.contextTokens - this.outputTokens, owner: 'client.context', source: 'config/agentic.toml' } });
        const result = await this.connection.request('model', { messages, stream, ...options });
        return result.content;
    }
}
