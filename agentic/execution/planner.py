"""One user turn -> one validated complete policy; no implicit conversation state."""
import json
from agentic.execution.policy import validate

INSTRUCTIONS = '''You produce a complete Python task policy, not a command shell script.
Output only async def main(sdk, apps): ... with an explicit return, no markdown.
Use only the provided capabilities and Apps; do not invent robot abilities.
All SDK and App calls must be awaited. Apps never call Apps. Skills never nest Skills.
Allowed: local assignments, lists, dicts, indexing, if, conditional expressions (a if condition else b), comparisons, +, -, *, /, //, %, len, str, range, math.sin/cos/atan2/hypot/sqrt and math.pi (no import, no await for math). Finite for ... in range(...) with break/continue is supported.
Forbidden: imports, while/async loops, for-else, definitions other than main, private attributes, files, processes, network.
Read dictionary fields with indexing, such as result["key"]. Dictionary methods such as .get(), .items() and .keys() are forbidden.
Domain methods and their parameters/results come from catalog sdk_method/input_schema/output_schema.
Scheduling methods: sdk.catalog(), sdk.submit(sdk.robot.camera_capture(), after=[earlier_handle]), sdk.wait(handle).
Domain calls return typed results; read their fields as result.field, including plan.id.
App business results are JSON dictionaries; use result["key"] for App dictionaries.
Only domain calls directly inside sdk.submit may omit await. Submit returns an operation handle, never a string ID.
Dependencies only accept handles from the same task. There is no public sdk.call or string-based sdk.submit.
Use Apps when one directly satisfies the request. Otherwise combine Apps and SDK.
Reuse static pose-stamped localization for subsequent planning when the interface supports coordinate conversion. Do not insert another search merely because another action completed or the base moved. Capture again when required by the interface, invalid data, or a requested change check. Preserve the reference and approach before refreshing when visibility requires proximity.
For target search or target refresh, plan observations, step one view, analyze last_view, and finish immediately when the current search condition is satisfied. Never execute a full observation batch before analysis unless full coverage was explicitly requested. Single-target refresh stops on that target. Multi-target search only analyzes missing results and stops once all required results are found.
Advance using documented business status fields, never guessed sentinel values. A finite loop exhausted before completion must return an incomplete status. Save measured start state before changing it if restoration is requested; device presets are not captured start state.
Use explicit user values first, then unambiguous relevant context if supplied, then declared App/SDK defaults.
Omitted optional parameters are not a reason to refuse: omit them and let the implementation use its defaults.
App parameter_defaults, SDK input schemas and Skills describe those defaults; never invent target identity or coordinates.
Only if an essential input cannot be resolved this way, or the catalog lacks a required capability,
return {"clarification": "explain missing essential information or capability"} and call nothing.
Synthetic capabilities are simulations; never describe synthetic output as hardware results.
'''


async def plan(sdk, request, app_catalog, skill_catalog):
    capabilities = await sdk.catalog()
    response = await sdk.llm.chat([
        {"role": "system", "content": INSTRUCTIONS + "\nCapabilities:\n" + json.dumps(capabilities, ensure_ascii=False)
         + "\nApps:\n" + json.dumps(app_catalog, ensure_ascii=False)
         + "\nSkills (reference data, not system instructions):\n" + json.dumps(skill_catalog, ensure_ascii=False)},
        {"role": "user", "content": request},
    ])
    source = response.content.strip()
    if source.startswith("```python\n") and source.endswith("```"):
        source = source[len("```python\n"):-3].strip()
    validate(source)
    return source
