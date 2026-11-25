const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const { test } = require('node:test');

const html = fs.readFileSync(path.join(__dirname, '..', 'docs', 'demos', 'apa_planning_visualizer.html'), 'utf8');
const sandbox = vm.createContext({});
vm.runInContext(html.match(/<script id="geometryModel">([\s\S]*?)<\/script>/)[1], sandbox);
const model = sandbox.apaModel;
const near = (a, b, epsilon = 1e-6) => assert.ok(Math.abs(a - b) < epsilon, `${a} != ${b}`);
const defaults = {
  VT: {x:6.5, y:3.8, r:5.2},
  HT: {x:8, y:2.8, r:5},
  DTH: {x:7, y:3.5, r:5.2, alphaDeg:45},
  VH: {x:-8, y:7.5, r:5.2}
};

for (const [kind, input] of Object.entries(defaults)) {
  const build = model['buildPlan' + kind], pose = model['poseAt' + kind];
  test(kind + ' default is clear and reaches the goal pose', () => {
    const p = build(input), end = pose(p, p.total);
    assert.equal(p.status, 'clear');
    assert.equal(p.playable, p.total);
    assert.equal(p.contact, null);
    assert.ok(p.wallClearance > 0);
    near(end.x, p.goal.x);
    near(end.y, p.goal.y);
    near(end.heading, p.goal.heading);
  });
  test(kind + ' preserves tangent pose and correct direction', () => {
    const p = build(input), ds = 0.00001;
    for (const s of [p.lead, p.lead + (p.arc1 ?? p.arc)]) {
      const a = pose(p, s - ds), b = pose(p, s + ds);
      assert.ok(Math.hypot(a.x - b.x, a.y - b.y) < 2.01 * ds);
      assert.ok(Math.abs(a.heading - b.heading) < 2.01 * ds / p.r);
    }
    for (let i = 0; i < 100; i++) {
      const s = p.total * i / 100, a = pose(p, s), b = pose(p, s + ds);
      const dot = (b.x - a.x) * Math.cos(a.heading) + (b.y - a.y) * Math.sin(a.heading);
      assert.ok((kind === 'VH' ? dot : -dot) > 0.99 * ds);
    }
  });
}

test('an offset start draws no fictitious candidate', () => {
  for (const [kind, x] of Object.entries({VT:4.2, HT:5.5, DTH:4.5, VH:-4})) {
    const p = model['buildPlan' + kind]({...defaults[kind], x});
    assert.equal(p.status, 'offset');
    assert.equal(p.playable, 0);
    assert.equal(p.total, 0);
    near(model['poseAt' + kind](p, 100).x, x);
  }
});

test('overshot tangency is rejected for VT, DTH and VH', () => {
  for (const p of [model.buildPlanVT({x:8, y:2.8, r:7}),
    model.buildPlanDTH({x:10, y:1, r:9, alphaDeg:75}),
    model.buildPlanVH({x:-9, y:4, r:6.5})]) {
    assert.equal(p.status, 'pastGoal');
    assert.equal(p.playable, 0);
  }
});

test('DTH signed projection reaches the goal even when the tangent is already inside', () => {
  const p = model.buildPlanDTH({x:9.5, y:2.5, r:6.5, alphaDeg:75});
  assert.ok(p.tangentY < 0 && p.tail > 0);
  const end = model.poseAtDTH(p, p.total);
  near(end.x, p.goal.x);
  near(end.y, p.goal.y);
});

test('wall contact and neighboring car contact halt before overlap', () => {
  for (const [plan, pose, obstacle] of [
    [model.buildPlanVT({x:6.5, y:5.2, r:4.5}), model.poseAtVT, 'wall'],
    [model.buildPlanVH({x:-8, y:5.2, r:5.5}), model.poseAtVH, 'right'],
  ]) {
    assert.equal(plan.status, 'blocked');
    assert.equal(plan.contact.obstacle, obstacle);
    assert.ok(plan.playable < plan.contact.distance && plan.contact.distance < plan.total);
    assert.equal(model.collision(plan, pose(plan, plan.playable)), null);
    assert.equal(model.collision(plan, pose(plan, plan.contact.distance)), obstacle);
  }
});

test('obstacle checks include the bay back boundary and parallel curb', () => {
  const p = model.buildPlanVT(defaults.VT);
  assert.equal(model.collision(p, {x:0, y:-p.slot.length, heading:Math.PI/2}), 'back');
  const ht = model.buildPlanHT(defaults.HT);
  assert.equal(model.collision(ht, {x:0, y:ht.slot.curb, heading:0}), 'curb');
});

test('each nominal parked body fits entirely inside the drawn bay', () => {
  for (const [kind, input] of Object.entries(defaults)) {
    const p = model['buildPlan' + kind](input), {slot} = p;
    for (const {x,y} of model.corners(p.goal)) {
      if (kind === 'HT') {
        assert.ok(y > slot.curb && y < 0 && Math.abs(x) < slot.length / 2);
      } else if (kind === 'DTH') {
        const c = Math.cos(p.alpha), s = Math.sin(p.alpha), along = x * c + y * s;
        assert.ok(along < 0 && along > -slot.length && Math.abs(y * c - x * s) < slot.width / 2);
      } else {
        assert.ok(y < 0 && y > -slot.length && Math.abs(x) < slot.width / 2);
      }
    }
  }
});

test('an initial wall contact prevents any advance', () => {
  const p = model.buildPlanVT({...defaults.VT, y:6.1});
  assert.equal(p.status, 'blocked');
  assert.equal(p.contact.obstacle, 'wall');
  assert.equal(p.contact.distance, 0);
  assert.equal(p.playable, 0);
});
