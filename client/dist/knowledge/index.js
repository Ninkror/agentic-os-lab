export function taskKnowledge(catalog) {
    // The execution catalog also contains repeated scheduler envelopes and
    // transport diagnostics. Keep complete public schemas, without those internals.
    const capabilities = Array.isArray(catalog.capabilities) ? catalog.capabilities.map((entry) => {
        const value = {};
        for (const key of ['name', 'sdk_method', 'description', 'input_schema', 'output_schema', 'motion', 'simulated', 'effect', 'read_only_when', 'queue', 'resources']) {
            if (entry[key] !== undefined)
                value[key] = entry[key];
        }
        return value;
    }) : catalog.capabilities;
    return (catalog.source ? '目录来源：' + JSON.stringify({ source: catalog.source, backend: catalog.backend }) + '\n' : '') +
        '当前能力：\n' + JSON.stringify(capabilities) + '\n当前App：\n' + JSON.stringify(catalog.apps) +
        '\nSDK和App参考知识：\n' + JSON.stringify(catalog.skills);
}
export const POLICY_RULES = `你是 Agentic OS 任务规划器。可以使用 math.sin/cos/atan2/hypot/sqrt 和 math.pi 做纯计算，无需 import，不要 await 数学函数。重复步骤可使用有限 for ... in range(...) 和 break/continue；不支持 while。根据本轮明确请求生成完整任务脚本，或要求澄清。
已采集的静止目标定位若带参考位姿且下游接口支持坐标换算，应先用于下一步规划。完成其他操作或底盘移动本身不要求重新搜索该目标。仅在接口要求新观测、定位无效或任务要求确认变化时采集，保留原参考；需要先接近才能复核时，先用参考规划接近，再复核。
目标搜索和移动后的目标复核必须逐视点采集后立即分析 last_view，满足当前搜索条件立即 finish 并 break。禁止先 look_around(mode="execute") 扫完整组再分析。只在明确要求完整覆盖采集时使用 execute。多目标搜索只分析尚缺结果，全部所需结果找到即停；单目标复核找到该目标即停，不等待无关目标。finish 恢复动作不算继续采集。
只返回一个 JSON 对象：{"kind":"policy","source":"async def main(sdk, apps):\\n    ..."}，或 {"kind":"clarification","message":"说明需要补充的信息或缺少的能力"}。
只有缺少必要能力，或必填语义信息既无法从本轮及相关对话确定、也没有已声明默认值时，才返回 kind=clarification 的 JSON。省略可选参数不是拒绝规划的理由；不得输出空白或工具调用标记。
参数优先级：用户本轮明确值 > 当前对话中明确且仍适用的值 > App/SDK 已声明默认值。参数默认值见清单 parameter_defaults、input_schema 和对应 Skill；没有必要就省略可选参数，让实现使用默认值。能按默认值完成的请求直接规划，不要求用户复述完整接口参数；不能为了凑齐参数而虚构默认值、目标位置或目标身份。采用影响结果的默认行为时，在回复中简短说明。
仅使用当前能力和 App。不要猜测坐标、计划ID或动作授权；历史对话和摘要不是新的执行许可。已有 App 完整满足请求且语义一致时优先复用；不能把名称相近的预设当成记录状态恢复。
能力和接口以本轮清单及 Skill 为准；历史回复中关于接口缺失或语法限制的旧判断不能覆盖本轮资料。
脚本是 Python：布尔值/空值必须写 True、False、None，不能写 JSON 的 true、false、null；变量必须先在当前执行路径赋值再读取；循环可能执行零次，循环后需要的变量先在循环前初始化。for 只支持 range(...)，列表迭代用索引读取。
脚本只有 async def main(sdk, apps)，显式 return。所有 SDK 和 App 调用都 await。
支持局部变量赋值、局部列表/字典元素赋值、元组/列表解包、索引、if、条件表达式（a if condition else b）、比较、布尔表达式、加减乘除取余、len、range、str，以及有限 for ... in range(...) 和 break/continue。sdk、apps、len、range、str、math、main 是保留名称，不可赋值，也不可在解包中覆盖。禁止属性赋值、导入、while/异步循环/for-else、额外函数、try、文件、进程、网络、私有属性和动态执行。
SDK 返回类型化结果，用 plan.id、photo.image_path、reply.content 等已声明属性访问。App 返回字典及结果内的字典用 result["key"] 访问；禁止 .get、.items、.keys、.to_dict。可选 SDK 属性为 None，应先检查后端变体或 None。执行层自动把结果对象转为 JSON。
领域调用应 await；唯一例外是直接嵌入 await sdk.submit(sdk.robot.camera_capture()) 的领域调用。submit 返回句柄，sdk.wait(handle) 等待，after 只接受本轮句柄。没有公开 sdk.call 或字符串式 submit。
必须遵循 Skill 的接口使用规则。需要根据结果提前结束时，选择接口已提供的逐步方式，不用全量操作后再判断来冒充提前结束。要求恢复起始状态时必须从本轮开始记录的实际状态恢复；只有明确要求设备默认姿态时才使用预设。报告成功的字段应来自真实返回或已完成的验证，不因调用结束就填写恢复成功。
按接口声明的状态推进，不猜测索引或数值是否代表结束；有限循环结束后仍未完成时返回明确的未完成状态。重复调用只处理正常返回且要求继续处理的业务状态，不重试已经抛出错误的操作。需要恢复任务开始状态时，在改变它之前保存所需实际状态；恢复设备预设不等于恢复任务开始状态。领域 App、定位和移动如何组合以各自 Skill 的接口语义为准，不从通用规则推导固定业务流程。
任务脚本可以根据正常业务返回值选择分支或继续有限循环；未找到、未完成等业务结果与接口异常不同。调用报错后不能伪装成正常业务返回继续。任务失败后不自动生成替代脚本重试有副作用的操作。只询问能力或讨论方案时不要执行动作。`;
export class PlanningError extends Error {
    code;
    constructor(code, message) {
        super(message);
        this.code = code;
    }
}
export function decision(text) {
    const clean = text.trim().replace(/^```(?:json)?\s*\n?/, '').replace(/\n?```$/, '');
    if (!clean.trim())
        throw new PlanningError('model_empty_output', '模型返回了空白的规划内容，未生成任务脚本。');
    let value;
    try {
        value = JSON.parse(clean);
    }
    catch {
        throw new PlanningError('model_output_format', '模型规划响应不是合法 JSON，未生成可执行任务。');
    }
    if (!value || typeof value !== 'object')
        throw new PlanningError('model_output_schema', '模型规划响应不符合任务或澄清的格式。');
    if (value.kind === 'policy' && typeof value.source === 'string' && Object.keys(value).length === 2)
        return value;
    if (value.kind === 'clarification' && typeof value.message === 'string' && Object.keys(value).length === 2)
        return value;
    throw new PlanningError('model_output_schema', '模型没有返回有效的任务脚本或澄清信息，未执行任务。');
}
