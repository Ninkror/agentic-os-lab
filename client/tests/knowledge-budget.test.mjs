import test from 'node:test';
import assert from 'node:assert/strict';
import {taskKnowledge} from '../dist/knowledge/index.js';

test('prompt retains full SDK contracts and skills while omitting repeated scheduler internals',()=>{
 const input={type:'object',properties:{reference:{type:'object',properties:{expires_at:{type:'number'}}}}};
 const output={type:'object',properties:{points_xy_m:{type:'array'}}};
 const text=taskKnowledge({capabilities:[{name:'robot.base_move_by',sdk_method:'sdk.robot.base_move_by',motion:true,simulated:false,input_schema:input,output_schema:output,resources:['robot.base'],resource_claims:[{name:'robot.base',mode:'exclusive'}],uncertain_resources:['robot.base'],contract_version:9}],apps:[],skills:[{id:'look_around',content:'Complete observation workflow'}]});
 assert.ok(text.includes(JSON.stringify(input)));assert.ok(text.includes(JSON.stringify(output)));
 assert.ok(text.includes('Complete observation workflow'));assert.ok(text.includes('"motion":true'));
 assert.ok(text.includes('"resources":["robot.base"]'));assert.ok(!text.includes('resource_claims'));assert.ok(!text.includes('uncertain_resources'));
});

import {Context} from '../dist/conversation/context.js';
import {compactReport} from '../dist/conversation/index.js';
test('context compacts every old fragment and retains newest messages',async()=>{
 const context=new Context(500);context.tokenBudget=2000;
 const text='BEGIN-OLD-'+('中'.repeat(5000))+'END-OLD';
 context.messages=[{role:'user',content:text},...Array.from({length:4},(_,i)=>({role:'assistant',content:'keep'+i}))];
 const seen=[];await context.compact({contextTokens:6000,outputTokens:1000,complete:async(messages)=>{seen.push(messages[1].content);return 'summary';}});
 const fragments=seen.map(v=>JSON.parse(v).messages.map(m=>m.content).join('')).join('');
 assert.equal(fragments,text);assert.equal(context.messages.length,4);assert.equal(context.messages[3].content,'keep3');
});
test('task summary retains old failed operations and original full error',()=>{
 const error={code:'joint_limit',details:{error_id:'root-id',observed:2000,effective_value:[0,1000],cause:{text:'x'.repeat(3000)}}};
 const report=compactReport({task_id:'abc',operations:[{capability:'failed',state:'failed',error},...Array.from({length:20},()=>({state:'succeeded'}))]});
 assert.deepEqual(report.operations[0].error,error);assert.equal(report.operations.length,13);assert.equal(report.operation_count,21);
 assert.equal(report.full_record,'var/tasks/abc/result.json');
});
