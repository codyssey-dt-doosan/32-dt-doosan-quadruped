import test from 'node:test';
import assert from 'node:assert/strict';
import { missionState, gasState, fallState, isFresh } from '../ui-state.js';

test('Home waypoint is still travelling until completion is received', () => {
  assert.equal(missionState('goto:Home').complete,false);
  assert.equal(missionState('goto:Home').returning,true);
  assert.equal(missionState('complete:Home').complete,true);
  assert.equal(missionState('settling:Home').complete,false);
  assert.equal(missionState('return_to_home: HOME').complete,true);
});
test('mission labels distinguish inspection, return and missing telemetry', () => {
  assert.equal(missionState('goto:North_Aisle').returning,false);
  assert.equal(missionState('goto:Return_Aisle').returning,true);
  assert.equal(missionState('dwell:Inspect_Gauges').title,'점검 중');
  assert.equal(missionState('waiting:odom').title,'수신 대기');
  assert.equal(missionState().title,'수신 대기');
});
test('unknown gas values never look healthy; exposure alarms survive zero concentration', () => {
  for (const value of [null,undefined,NaN,Infinity]) assert.equal(gasState(value).tone,'neutral');
  assert.equal(gasState(0).tone,'ok');
  assert.equal(gasState(20).tone,'warn');
  assert.equal(gasState(50).tone,'danger');
  assert.equal(gasState(0,true).tone,'danger');
});
test('fall status never treats missing or failed recovery as healthy', () => {
  assert.equal(fallState(null).tone,'neutral');
  assert.equal(fallState('idle').tone,'ok');
  assert.equal(fallState('failed').tone,'danger');
  assert.equal(fallState('fallen').tone,'danger');
});
test('missing, future and stale telemetry stays unavailable', () => {
  assert.equal(isFresh(undefined,10000),false);
  assert.equal(isFresh(12000,10000),false);
  assert.equal(isFresh(5000,10000),true);
  assert.equal(isFresh(4999,10000),false);
});
